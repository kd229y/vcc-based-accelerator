#include "Vycb_sim_top.h"

#include <array>
#include <cstdlib>
#include <ctime>
#include "point_reduce.h"
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(YCB_NOR) && !defined(VCC_ASIC)
#include "nor_flash_model.h"
#endif

using Pose = std::array<uint16_t, 7>;

struct PlanResult {
    unsigned status, cycles, iterations;
};

#ifdef VCC_ENDPOINT_CHECK
static const char* plan_result(unsigned status) {
    switch (status) {
        case 0: return "SUCCESS";
        case 1: return "SEARCH_FAILED";
        case 2: return "CAPACITY_EXCEEDED";
        case 5: return "START_COLLISION";
        case 6: return "GOAL_COLLISION";
        default: throw std::runtime_error("PLE planning error " + std::to_string(status));
    }
}
#endif

class Sim {
public:
    Vycb_sim_top dut;
#ifdef VCC_ASIC
    uint64_t ticks = 0;
    // 50 MHz, 1 ps precision. Service sub-cycle Flash events before each edge.
    void advance_half_period() {
        auto* context = Verilated::threadContextp();
        const auto edge = context->time() + 10000;
        while (dut.eventsPending() && dut.nextTimeSlot() < edge) {
            context->time(dut.nextTimeSlot());
            dut.eval();
        }
        context->time(edge);
    }
#elif defined(YCB_NOR)
    NorFlashModel nor;
#endif

    void low() {
#ifdef VCC_ASIC
        advance_half_period();
#endif
        dut.clk = 0;
        dut.eval();
    }

    void high() {
#ifdef VCC_ASIC
        ++ticks;
        advance_half_period();
#endif
        dut.clk = 1;
        dut.eval();
#if defined(YCB_NOR) && !defined(VCC_ASIC)
        dut.flash_miso = nor.update(dut.flash_cs_n, dut.flash_sck, dut.flash_mosi);
#endif
    }

    bool tick() {
        low();
        bool accepted = dut.pt2_valid && dut.pt2_ready;
        high();
        return accepted;
    }

    void write(unsigned address, uint32_t data) {
        dut.awaddr = address;
        dut.wdata = data;
        dut.awvalid = dut.wvalid = dut.bready = 1;
        for (unsigned wait = 0; wait < 100; ++wait) {
            low();
            const bool aw = dut.awvalid && dut.awready;
            const bool w = dut.wvalid && dut.wready;
            const bool response = dut.bvalid;
            high();
            if (aw) dut.awvalid = 0;
            if (w) dut.wvalid = 0;
            if (response) {
                dut.bready = 0;
                return;
            }
        }
        throw std::runtime_error("AXI write timed out");
    }

    uint32_t read(unsigned address) {
        dut.araddr = address;
        dut.arvalid = dut.rready = 1;
        for (unsigned wait = 0; wait < 100; ++wait) {
            low();
            const bool ar = dut.arvalid && dut.arready;
            const bool response = dut.rvalid;
            const auto data = dut.rdata;
            high();
            if (ar) dut.arvalid = 0;
            if (response) {
                dut.rready = 0;
                return data;
            }
        }
        throw std::runtime_error("AXI read timed out");
    }

    void write_pose(unsigned address, const Pose& pose) {
        for (size_t joint = 0; joint < 6; joint += 2)
            write(address + 2 * joint, uint32_t(pose[joint + 1]) << 16 | pose[joint]);
        write(address + 12, pose[6]);
    }

    PlanResult plan(const Pose& start, const Pose& goal, unsigned max_iters) {
        write_pose(0x040, start);
        write_pose(0x050, goal);
        write(0x010, 0xC | dut.wbuf);
        write(0x028, max_iters);
        write(0x000, 5);
        for (unsigned poll = 0; poll < 1000000; ++poll) {
            const auto status = read(0x004);
            if ((status & 0x102) == 0x102) {
                const auto cycles = read(0x0C0);
                const auto iterations = read(0x080);
                write(0x008, 1);
                return {unsigned((status >> 4) & 15), cycles, iterations};
            }
            for (unsigned cycle = 0; cycle < 32; ++cycle) tick();
        }
        const auto final_status = read(0x004);
        const auto plan_cycles = read(0x0C0);
        const auto iterations = read(0x080);
        const auto edges = read(0x0C4);
        const auto env_queries = read(0x0CC);
#ifdef YCB_NOR
        const auto flash_fills = dut.flash_fills;
        const auto flash_state = (unsigned(dut.flash_failed) << 3) |
                                 (unsigned(dut.flash_busy) << 2) | unsigned(dut.flash_valid);
        throw std::runtime_error(
            "PLE did not finish: status=" + std::to_string(final_status) +
            " plan_cycles=" + std::to_string(plan_cycles) +
            " iterations=" + std::to_string(iterations) +
            " edges=" + std::to_string(edges) +
            " env_queries=" + std::to_string(env_queries) +
            " flash_fills=" + std::to_string(flash_fills) +
            " flash_state=" + std::to_string(flash_state) +
            " fill_count=" + std::to_string(dut.flash_debug_fill_count) +
            " fill_offset=" + std::to_string(dut.flash_debug_fill_offset) +
            " store_state=" + std::to_string(dut.flash_debug_state));
#else
        throw std::runtime_error("PLE did not finish: status=" + std::to_string(final_status) +
                                 " plan_cycles=" + std::to_string(plan_cycles) +
                                 " iterations=" + std::to_string(iterations) +
                                 " edges=" + std::to_string(edges) +
                                 " env_queries=" + std::to_string(env_queries));
#endif
    }

    std::vector<Pose> read_path() {
        const auto length = read(0x088);
        if (length < 2 || length > 64) throw std::runtime_error("Invalid PLE path length");
        std::vector<Pose> path(length);
        for (size_t i = 0; i < length; ++i)
            for (size_t joint = 0; joint < 7; joint += 2) {
                const auto word = read(0x400 + 16 * i + 2 * joint);
                path[i][joint] = uint16_t(word);
                if (joint < 6) path[i][joint + 1] = uint16_t(word >> 16);
            }
        return path;
    }

    bool path_clear(const Pose& start, const std::vector<Pose>& path, uint64_t& cycles) {
        // Edge sampling omits t=0. Following a path removes visited waypoints,
        // so the first remaining waypoint need not be the current pose.
        if (!path.empty() && path.front() != start) {
            const auto here = plan(start, start, 0);
            cycles += here.cycles;
            if (here.status == 1) return false;
            if (here.status != 0) throw std::runtime_error("PLE returned an error at current pose");
        }
        auto previous = start;
        for (const auto& next : path) {
            const auto check = plan(previous, next, 0);
            cycles += check.cycles;
            if (check.status == 1) return false;
            if (check.status != 0) throw std::runtime_error("PLE returned an error during path recheck");
            previous = next;
        }
        return true;
    }
};

int main(int argc, char** argv) try {
    Verilated::commandArgs(argc, argv);
#ifdef VCC_ASIC
    if (argc != 3) throw std::runtime_error("Expected CSV output path and cache policy");
#else
    if (argc != 2) throw std::runtime_error("Expected a CSV output path");
#endif
    std::ofstream report(argv[1]);
#ifdef VCC_CAPTURE_MAP
    std::ofstream maps(std::string(argv[1]) + ".points", std::ios::binary);
    if (!maps) throw std::runtime_error("Could not open point comparison file");
#endif
    if (!report) throw std::runtime_error("Could not open the CSV output");
    const bool follow = std::getenv("VCC_FOLLOW_PATH") != nullptr;
    std::ifstream trace;
    const bool playback = std::getenv("VCC_REPLAY") != nullptr;
    if (playback) trace.open(std::string(argv[1])+".trace");
    Sim sim;
    auto& dut = sim.dut;
    Pose start{}, goal{};
    std::array<uint32_t, 7> shifts{};
    std::array<float, 12> transform{};
    uint32_t max_iters = 0;
    auto read_bytes = [](auto& value) {
        if (!std::cin.read(reinterpret_cast<char*>(&value), sizeof value))
            throw std::runtime_error("Incomplete simulation configuration");
    };
    read_bytes(max_iters);
    if (max_iters != 0) {
        read_bytes(start);
        read_bytes(goal);
        read_bytes(shifts);
        read_bytes(transform);
    }

    dut.rst = 1;
    dut.start = dut.wbuf = dut.pt2_valid = 0;
    dut.awvalid = dut.wvalid = dut.bready = dut.arvalid = dut.rready = 0;
    for (int i = 0; i < 4; ++i) sim.tick();
    dut.rst = 0;
    if (max_iters != 0)
        for (size_t joint = 0; joint < shifts.size(); ++joint)
            sim.write(0x060 + 4 * joint, shifts[joint]);
    // The calibration and point format are fixed for this invocation. Only
    // the last successfully published payload can be a cache hit.
    bool have_map = false;
    std::vector<uint32_t> published, payload;
    const bool reduce_input = std::getenv("VCC_COMPACT_INPUT") != nullptr;
    const bool allow_reuse = std::getenv("VCC_FORCE_REBUILD") == nullptr;
    // Bound the optional history without narrowing the input or map limits.
    // A conflict-heavy stream may still contain more than 10,240 groups.
    constexpr size_t history_words = 3 * 10240 + 3;
    if (allow_reuse && reduce_input) published.reserve(history_words);
#ifdef VCC_CAPTURE_MAP
    std::array<uint64_t, 10240> sorted_points{};
#endif
    std::vector<Pose> path;
    report << "frame,raw_points,kept,cells,changed,union,rebuild,repacked,build_cycles,status,"
              "check_cycles,plan_cycles,total_cycles,action,plan_status,iterations,waypoints"
#ifdef YCB_NOR
              ",flash_commit_cycles,nor_cell_fills"
#ifdef VCC_ASIC
              ",frame_cycles,frame_ms,within_30ms,program_bursts,nor_read_bursts,nor_read_bytes,"
              "staging_cell_fills,cache_evictions,point_grants,cache_hits,cache_misses,verify_bytes,host_reused,retried,compare_bytes,skipped_programs"
#ifdef VCC_DELTA
              ",delta_points,retained_lines,reused_lines,compare_bytes,rebases,delta_cycles,history_bytes,skipped_cells,skipped_points"
              ",words_reused,bursts_avoided,update_bursts"
#endif
#ifdef VCC_ENDPOINT_CHECK
              ",plan_result,sent_points,host_transform_us,host_reduce_us,host_compare_us"
#endif
#endif
#endif
              "\n";
    for (;;) {
        uint32_t header[2]{};
        std::cin.read(reinterpret_cast<char*>(header), sizeof header);
        if (std::cin.eof() && std::cin.gcount() == 0) break;
        if (!std::cin) return 2;
        const auto frame = header[0];
        const auto count = header[1];
        size_t words = size_t(count) * 3;
        payload.assign(words + 3, 0);
        if (!std::cin.read(reinterpret_cast<char*>(payload.data()), words * sizeof(uint32_t))) return 2;
        const auto host_begin = std::clock();
        if (max_iters != 0) {
            for (size_t word = 0; word < words; word += 3) {
                float optical[3];
                std::memcpy(optical, &payload[word], sizeof optical);
                for (size_t axis = 0; axis < 3; ++axis) {
                    const auto row = 4 * axis;
                    const float base = transform[row] * optical[0] + transform[row + 1] * optical[1] +
                                       transform[row + 2] * optical[2] + transform[row + 3];
                    std::memcpy(&payload[word + axis], &base, sizeof base);
                }
            }
        }

        const auto transformed = std::clock();
        if (reduce_input) {
            point_reduce::compact(payload);
            words = payload.size() - 3;
        }
        const auto reduced = std::clock();
#ifdef VCC_ASIC
        if (playback) {
            unsigned index, length;
            if (!(trace>>index>>length) || index!=frame || length>64)
                throw std::runtime_error("Invalid reference path");
            path.resize(length);
            for (auto& v:start) trace >> v;
            for (auto& p:path) for (auto& v:p) trace >> v;
            if (!trace) throw std::runtime_error("Incomplete trace");
        }
        const auto frame_start = sim.ticks;
        const auto programs = dut.programs;
        const auto verified = dut.verified_words, probed = dut.probe_words, skipped = dut.skipped_programs;
        const auto bursts = dut.read_bursts;
        const auto read_words = dut.read_words;
        const auto stage_fills = dut.stage_fills;
        const auto evictions = dut.evictions;
        const auto grants = dut.grants;
        const auto direct_hits = dut.direct_hits;
#endif
        const auto compare_begin = std::clock();
        bool reuse = false;
#ifdef YCB_NOR
        reuse = allow_reuse && have_map && !dut.flash_busy && !dut.flash_failed &&
                (dut.flash_valid & (1u << dut.wbuf)) && dut.status == 0 &&
                published == payload;
#ifdef VCC_DELTA
        // A merged frame can contain stale observations. They must age even
        // if the next input is identical. Skip only a clean, non-merged frame.
        reuse = reuse && !dut.repacked;
#endif
#endif
        auto cache_cpu = std::clock() - compare_begin;
        if (!reuse) {
            dut.npoints = uint32_t(words/3);
            dut.wbuf = 0; // one environment
            dut.start = 1;
            dut.pt2_valid = 0;
            sim.tick();
            dut.start = 0;
            size_t sent = 0;
            unsigned ticks = 0;
            while (!dut.done_pulse && ticks < 5000000) {
                dut.pt2_valid = sent < words;
                if (dut.pt2_valid)
                    for (size_t word = 0; word < 6; ++word)
                        dut.pt2_data[word] = payload[sent + word];
                if (sim.tick()) sent += 6;
#ifdef VCC_CAPTURE_MAP
                if (dut.capture_valid) sorted_points.at(dut.capture_index) = dut.capture_q;
#endif
                ++ticks;
            }
            if (!dut.done_pulse || sent < words) {
                std::cerr << "Frame " << frame << " did not complete its input/build\n";
                return 3;
            }
            if (dut.status != 0) {
                std::cerr << "Frame " << frame << " failed with build status " << unsigned(dut.status) << '\n';
                return 4;
            }
            have_map = true;
        }
        const auto build_cycles = reuse ? 0u : unsigned(dut.cycles - dut.flash_cycles); // blocked cycles already inside builder
#ifdef VCC_CAPTURE_MAP
        maps.write(reinterpret_cast<const char*>(sorted_points.data()), dut.kept * sizeof(uint64_t));
        if (!maps) throw std::runtime_error("Could not write sorted points");
#endif
        uint32_t flash_cycles = 0;
#ifdef YCB_NOR
        dut.pt2_valid = 0;
        sim.tick();
        unsigned flash_ticks = 0;
        while (dut.flash_busy && flash_ticks < 5000000) {
            sim.tick();
            ++flash_ticks;
        }
        if (dut.flash_busy || dut.flash_failed || (dut.flash_valid & (1u << dut.wbuf)) == 0)
            throw std::runtime_error("NOR/SRAM map publication failed on frame " + std::to_string(frame));
        if (!reuse && allow_reuse) {
            const auto copying = std::clock();
            if (!reduce_input) {
                published.swap(payload);
            } else if (payload.size() <= history_words) {
                published.assign(payload.begin(), payload.end());
            } else {
                // Invalidate the previous match; always publish this entire frame.
                published.clear();
            }
            cache_cpu += std::clock() - copying;
        }
        flash_cycles = reuse ? 0 : dut.flash_cycles;
#ifdef VCC_DELTA
        if (!dut.rebuild && !dut.rebases && flash_cycles != 0)
#else
        if (!dut.rebuild && flash_cycles != 0)
#endif
            throw std::runtime_error("A small update wrote to NOR");
        const auto fills_before = dut.flash_fills;
#endif
        uint64_t check_cycles = 0;
        bool retried = false;
        PlanResult result{};
        const char* action = "map_only";
        // Full map publication invalidates PTS lines, not the stored joint path.
        if (max_iters != 0) {
            if (!path.empty() && sim.path_clear(start, path, check_cycles)) {
                action = "keep";
            } else {
                action = path.empty() ? "plan" : "replan";
                const bool blocked=!path.empty();
                const uint32_t shifted[7] = {113532160u,4169906176u,456755456u,1405853440u,746756608u,3313767168u,1055225856u};
                if (blocked)
                    for (unsigned j=0;j<7;++j) sim.write(0x060+4*j,shifted[j]);
                result = sim.plan(start, goal, max_iters);
                if (frame == 0 && result.status == 1 && std::getenv("VCC_STATIC_RETRY")) {
                    retried = true;
                    for (unsigned j=0;j<7;++j) sim.write(0x060+4*j,shifted[j]);
                    auto second = sim.plan(start,goal,max_iters);
                    second.cycles += result.cycles;
                    second.iterations += result.iterations;
                    result = second;
                }
                if (blocked)
                    for (unsigned j=0;j<7;++j) sim.write(0x060+4*j,shifts[j]);
#ifdef VCC_ENDPOINT_CHECK
                plan_result(result.status);
                if ((result.status == 5 || result.status == 6) &&
                    (result.iterations || sim.read(0x088) != 0 || sim.read(0x0C4) != 0))
                    throw std::runtime_error("Endpoint collision returned search iterations or a path");
#else
                if (result.status >= 3) throw std::runtime_error("PLE returned a planning error");
#endif
                path = result.status == 0 ? sim.read_path() : std::vector<Pose>{};
                if (retried && !result.status &&
                    (path.empty() || path.back()!=goal || !sim.path_clear(start,path,check_cycles)))
                    throw std::runtime_error("Invalid retry path");
            }
        }
        report << frame << ',' << count << ',' << dut.kept << ',' << dut.ncells << ','
               << (reuse ? 0u : dut.changed) << ',' << (reuse ? 0u : dut.union_count) << ',' << unsigned(!reuse && dut.rebuild) << ','
               << unsigned(!reuse && dut.repacked) << ',' << build_cycles << ',' << unsigned(dut.status) << ','
               << check_cycles << ',' << result.cycles << ','
               << build_cycles + flash_cycles + check_cycles + result.cycles
#ifdef VCC_DELTA
                   + (reuse ? 0 : dut.delta_cycles)
#endif
               << ','
               << action << ',';
        if (max_iters != 0) report << result.status;
        report << ',' << result.iterations << ',' << path.size();
#ifdef YCB_NOR
        report << ',' << flash_cycles << ',' << dut.flash_fills - fills_before;
#ifdef VCC_ASIC
        const auto elapsed = sim.ticks - frame_start;
        report << ',' << elapsed << ',' << elapsed / 50000.0 << ',' << (elapsed <= 1500000)
               << ',' << dut.programs - programs << ',' << dut.read_bursts - bursts
               << ',' << 32ull * (dut.read_words - read_words) << ',' << dut.stage_fills - stage_fills
               << ',' << dut.evictions - evictions << ',' << dut.grants - grants
               << ',' << dut.direct_hits - direct_hits
               << ',' << (dut.flash_fills - fills_before) + (dut.stage_fills - stage_fills)
               << ',' << 32ull*(dut.verified_words-verified)
               << ',' << unsigned(reuse) << ',' << unsigned(retried);
        if (reuse && dut.programs != programs) throw std::runtime_error("Reuse wrote flash");
#ifdef VCC_DELTA
        if (!reuse && dut.programs - programs !=
                ((dut.rebuild || dut.rebases) ? (dut.kept+111u)/112u : 0))
            throw std::runtime_error("Incorrect full-base write count");
        report << ',' << dut.delta_points;
        if (reuse) report << ",0,0,0,0,0,0,0,0,0,0,0";
        else report << ',' << dut.retained_lines << ',' << dut.reused_lines
                    << ',' << 32ull*dut.compare_words << ',' << dut.rebases << ',' << dut.delta_cycles
                    << ',' << 32ull*dut.history_words << ',' << dut.skipped_cells << ',' << dut.skipped_points
                    << ',' << dut.words_reused << ',' << dut.bursts_avoided << ',' << dut.update_bursts;
#else
        if (dut.stage_fills || dut.flash_busy || (!reuse &&
                (dut.programs-programs + dut.skipped_programs-skipped != (dut.kept+111u)/112u)))
            throw std::runtime_error("Invalid stream burst count");
        report << ',' << 32ull*(dut.probe_words-probed) << ',' << dut.skipped_programs-skipped;
#endif
#ifdef VCC_ENDPOINT_CHECK
        report << ',' << (max_iters ? plan_result(result.status) : "")
               << ',' << (reuse ? 0 : words/3)
               << ',' << (transformed - host_begin) * 1e6 / CLOCKS_PER_SEC
               << ',' << (reduced - transformed) * 1e6 / CLOCKS_PER_SEC
               << ',' << cache_cpu * 1e6 / CLOCKS_PER_SEC;
#endif
#endif
#endif
        report << std::endl;
        if (!path.empty() && path.back()!=goal) throw std::runtime_error("Wrong goal");
        std::cout << "POSE " << frame;
        for (auto q:start) std::cout << " " << int(int16_t(q));
        std::cout << std::endl;
        if (!frame) for (auto p:path) {
            std::cout << "PATH";
            for (auto q:p) std::cout << " " << int(int16_t(q));
            std::cout << std::endl;
        }
        if (follow && elapsed <= 1500000 && !path.empty()) {
            while (path.size()>1 && path.front()==start) path.erase(path.begin());
            int span=0;
            for (int j=0;j<7;j++) {
                int d=int16_t(path.front()[j])-int16_t(start[j]);
                if (std::abs(d)>span) span=std::abs(d);
            }
            const int limit=60;
            if (span<=limit) start=path.front();
            else for (int j=0;j<7;j++) {
                int d=int16_t(path.front()[j])-int16_t(start[j]);
                start[j]=uint16_t(int16_t(start[j])+d*limit/span);
            }
            while (path.size()>1 && path.front()==start) path.erase(path.begin());
        }

        if (!report) throw std::runtime_error("Could not write a CSV result");
    }
    dut.final();
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 5;
}
