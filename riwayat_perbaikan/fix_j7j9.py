"""J7-J9 (header SMD 1.27 mm) dibiarkan sebagai pad: kecualikan dari BOM dan file posisi.
Pakai: python fix_j7j9.py <in.kicad_pcb> <out.kicad_pcb>"""
import pcbnew, sys, os
src, dst = sys.argv[1], sys.argv[2]
assert os.path.exists(os.path.splitext(src)[0] + '.kicad_pro')
b = pcbnew.LoadBoard(src)
for r in ('J7', 'J8', 'J9'):
    fp = b.FindFootprintByReference(r)
    a = fp.GetAttributes()
    fp.SetAttributes(a | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    print(r, a, '->', fp.GetAttributes())
pcbnew.SaveBoard(dst, b)
