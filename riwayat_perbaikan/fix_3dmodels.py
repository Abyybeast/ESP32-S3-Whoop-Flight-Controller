"""Model 3D pengganti (kosmetik) untuk footprint yang modelnya tidak ada di library KiCad 9.
Tidak memengaruhi Gerber/BOM/CPL. Pakai: python fix_3dmodels.py <in.kicad_pcb> <out.kicad_pcb>"""
import pcbnew, sys, os
src, dst = sys.argv[1], sys.argv[2]
assert os.path.exists(os.path.splitext(src)[0] + '.kicad_pro')
NEW = {'U1': '${KIPRJMOD}/drone.3dshapes/ESP32-S3-MINI-1_kotak.wrl',
       'U2': '${KICAD9_3DMODEL_DIR}/Package_SON.3dshapes/Texas_S-PVSON-N10.step',
       'U3': '${KICAD9_3DMODEL_DIR}/Package_DFN_QFN.3dshapes/QFN-24-1EP_4x4mm_P0.5mm_EP2.6x2.6mm.step',
       'J6': '${KIPRJMOD}/drone.3dshapes/USB_C_HRO_TYPE-C-31-M-12_kotak.wrl'}
b = pcbnew.LoadBoard(src)
for ref, fn in NEW.items():
    fp = b.FindFootprintByReference(ref)
    ms = list(fp.Models())
    assert len(ms) == 1, (ref, len(ms))
    m = pcbnew.FP_3DMODEL()               # list(fp.Models()) berisi salinan: ganti lewat clear + push_back
    m.m_Filename = fn
    m.m_Offset, m.m_Scale, m.m_Rotation, m.m_Show = ms[0].m_Offset, ms[0].m_Scale, ms[0].m_Rotation, ms[0].m_Show
    m.m_Opacity = ms[0].m_Opacity
    fp.Models().clear(); fp.Models().push_back(m)
    print(ref, ms[0].m_Filename.split('/')[-1], '->', list(fp.Models())[0].m_Filename)
pcbnew.SaveBoard(dst, b)
