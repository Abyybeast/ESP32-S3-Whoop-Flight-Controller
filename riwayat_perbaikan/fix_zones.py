"""TODO 0: beri net pada zona pour (GND_POUR -> /GND, VBAT_POUR -> /VBAT), isi ulang.
Pakai: python fix_zones.py <in.kicad_pcb> <out.kicad_pcb>"""
import pcbnew, sys
src, dst = sys.argv[1], sys.argv[2]
b = pcbnew.LoadBoard(src)
NET = {'GND_POUR': '/GND', 'VBAT_POUR': '/VBAT'}
for z in b.Zones():
    if z.GetIsRuleArea(): continue
    name = z.GetZoneName()
    assert name in NET, name
    z.SetNet(b.FindNet(NET[name]))
    print(name, [b.GetLayerName(l) for l in z.GetLayerSet().Seq()], '->', z.GetNetname(),
          'island_mode', z.GetIslandRemovalMode(), 'pad_conn', z.GetPadConnection())
for fp in b.GetFootprints():
    for z in fp.Zones():
        if fp.GetReference() == 'U3':
            print('U3 keepout copperpour_not_allowed', z.GetDoNotAllowZoneFills() if hasattr(z, 'GetDoNotAllowZoneFills') else z.GetDoNotAllowCopperPour())
# pad GND kecil yang hanya kebagian 1 spoke thermal (starved_thermal): sambung solid ke pour
for ref, nums in {'U2': ['3'], 'J6': ['A1', 'B12'], 'C11': ['2']}.items():
    for p in b.FindFootprintByReference(ref).Pads():
        if p.GetNumber() in nums:
            assert p.GetNetname() == '/GND'
            p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
            print('zone connect FULL:', ref, p.GetNumber())
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
for z in b.Zones():
    if z.GetIsRuleArea(): continue
    for l in z.GetLayerSet().Seq():
        fp = z.GetFilledPolysList(l)
        print('  fill', z.GetZoneName(), b.GetLayerName(l), 'polygons', fp.OutlineCount(),
              'area mm2', round(fp.Area() / 1e12, 1))
pcbnew.SaveBoard(dst, b)
print('saved', dst)
