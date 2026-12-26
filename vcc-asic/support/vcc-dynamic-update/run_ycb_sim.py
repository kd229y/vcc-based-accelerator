import ast
import math
import struct


def read_frame(path):
    with path.open('rb') as file:
        prefix = file.read(8)
        if prefix == b'\x93NUMPY\x01\x00':
            length = struct.unpack('<H', file.read(2))[0]
        elif prefix in (b'\x93NUMPY\x02\x00', b'\x93NUMPY\x03\x00'):
            length = struct.unpack('<I', file.read(4))[0]
        else:
            raise ValueError(f'Unsupported NPY format: {path}')
        header = ast.literal_eval(file.read(length).decode('ascii').strip())
        payload = file.read()
    shape = header['shape']
    if (len(shape) != 2 or shape[1] != 3 or header['descr'] != '<f4' or header['fortran_order']
            or len(payload) != 12 * shape[0]):
        raise ValueError(f'Expected a C-contiguous little-endian float32 XYZ frame: {path}')
    return shape[0], payload


def planning_header(case):
    max_iters = case.get('max_iters', 3000)
    if type(max_iters) is not int or not 1 <= max_iters <= 3000:
        raise ValueError('max_iters must be an integer from 1 to 3000')
    values = []
    for key in ('start', 'goal'):
        pose = case[key]
        if len(pose) != 7 or any(type(joint) is not int or not -32768 <= joint <= 32767 for joint in pose):
            raise ValueError(f'{key} must contain seven Q12 joint angles')
        values.extend(pose)
    shifts = case.get('shift', [0] * 7)
    if len(shifts) != 7 or any(type(shift) is not int or not 0 <= shift <= 0xffffffff for shift in shifts):
        raise ValueError('shift must contain seven unsigned 32-bit integers')
    transform = case['camera_to_sim_base']
    if len(transform) != 3 or any(len(row) != 4 for row in transform):
        raise ValueError('camera_to_sim_base must have 3 rows and 4 columns')
    coefficients = [value for row in transform for value in row]
    if not all(math.isfinite(value) for value in coefficients):
        raise ValueError('The camera transform must be finite')
    return struct.pack('<I14h7I12f', max_iters, *values, *shifts, *coefficients)
