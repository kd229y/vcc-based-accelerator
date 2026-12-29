"""WSL: instrument temporary simulation copies, preserve each bitstream source."""
from pathlib import Path
import re,shutil,sys,tempfile,time,traceback
HERE=Path(__file__).resolve().parent
PARENT=HERE.parent
OUT=HERE/'results'/'simulation'
sys.path.insert(0,str(PARENT))
import compile as compiler

def replace(path,before,after,expected=1):
    s=path.read_text()
    if s.count(before)!=expected:raise ValueError((path,before,s.count(before)))
    path.write_text(s.replace(before,after))

def build(k):
    folder=OUT/k
    folder.mkdir(exist_ok=True,parents=True)
    with tempfile.TemporaryDirectory(prefix='vcc256-') as tmp:
        compiler.ROOT=w=Path(tmp)
        rtl=w/k/'rtl'
        shutil.copytree(HERE/k/'rtl',rtl)
        host=(w/k if k=='stream' else w)/'host'
        shutil.copytree((PARENT/k if k=='stream' else PARENT)/'host',host)
        assert re.search(r'NODE_CAP\s*=\s*256;', (rtl/'ple_pkg.sv').read_text())
        top=rtl/'ycb_sim_top.sv'
        replace(top,'input logic clk, rst, start, wbuf,','''input logic clk, rst, start, wbuf,
    output logic [15:0] obs_start, obs_goal,''')
        replace(top,'if (PLAN != 0) begin : g_plan','''if (PLAN != 0) begin : g_plan
        initial if (u_pc.u_ple.u_core.CAP != 256) $fatal(1,"Unexpected tree depth");
        assign obs_start=u_pc.u_ple.size_start;
        assign obs_goal=u_pc.u_ple.size_goal;''')
        # Log only the branch taken. No extra AXI access, cycles or control logic.
        core=rtl/'ple_core.sv'
        replace(core,"if (n_t[a_sel] == NW'(CAP)) begin",
                """if (n_t[a_sel] == NW'(CAP)) begin $display("VCC_LIMIT TREE");""",2)
        replace(core,"9'(nb) > 9'(PATH_CAP)) begin status <= ST_FAIL_CAP;",
                """9'(nb) > 9'(PATH_CAP)) begin $display("VCC_LIMIT PATH"); status <= ST_FAIL_CAP;""")
        cpp=host/'single.cpp'
        replace(cpp,'Vycb_sim_top dut;','Vycb_sim_top dut;\n    unsigned peak_start=0,peak_goal=0;')
        replace(cpp,'                const auto iterations = read(0x080);','''                const auto iterations = read(0x080);
                if (max_iters) {
                    if (dut.obs_start > 256 || dut.obs_goal > 256) throw std::runtime_error("tree size overflow");
                    if (dut.obs_start > peak_start) peak_start = dut.obs_start;
                    if (dut.obs_goal > peak_goal) peak_goal = dut.obs_goal;
                }''')
        replace(cpp,'const auto frame_start = sim.ticks;','sim.peak_start = sim.peak_goal = 0;\n        const auto frame_start = sim.ticks;')
        replace(cpp,'host_compare_us"','host_compare_us,peak_start,peak_goal"')
        replace(cpp,'report << std::endl;',"""report << ',' << sim.peak_start << ',' << sim.peak_goal << std::endl;""")
        try:compiler.build(k)
        finally:
            log=w/'results'/k/'compile.log'
            if log.exists():shutil.copyfile(log,folder/'compile.log')
        shutil.copyfile(w/'results'/k/'sim',folder/'sim')

if __name__=='__main__':
    OUT.mkdir(exist_ok=True,parents=True)
    failed=[]
    for kind in sys.argv[1:] or ['sram','delta','stream']:
        state=OUT/(kind+'.build.txt')
        print(time.ctime(),kind,flush=True)
        state.write_text('BUILDING\n')
        try:build(kind)
        except Exception:
            failed.append(kind)
            state.write_text('FAILED\n'+traceback.format_exc())
            traceback.print_exc()
        else:state.write_text('COMPLETE\n')
    sys.exit(int(bool(failed)))
