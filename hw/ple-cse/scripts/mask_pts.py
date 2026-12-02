#!/usr/bin/env python3
# PTS trace (absolute 16-bit coordinates) -> 11-bit offsets from the query-cell origin, as cse_env_mem stores them
#   mask_pts.py <in.hex> <out.hex>
import sys
words = open(sys.argv[1]).read().split()
open(sys.argv[2], 'w').write(''.join('%04x\n' % (int(w, 16) & 0x7ff) for w in words))
