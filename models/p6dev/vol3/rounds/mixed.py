from place import *
leave={'body_L':'左髋组合姿态与膝部硬件出现新增接触，保留原壳。','body_R':'单侧只省约 0.56 g，先保留与左壳配套的原接缝和外形。','F04_bearing_cover':'压盖厚度仅约 1.7 mm，15 件收益不足 0.25 g，优先保证轴承压紧。','face':'面板增重，细网格复核刚度不足。','head_pitch_yaw':'切片增重，保留已有偏航让位。','head_yaw_roll':'切片增重，保留已有运动余隙。','neck_front':'切片增重，保留颈部承力杆。','neck_rear':'切片增重，最弱组合刚度低于筛选值。','left_foot':'切片增重，保留足底与接地区域。','right_foot':'切片增重，保留足底与接地区域。'}
def mix():return {k:v for k,v in parts().items()if k not in leave}
if __name__=='__main__':run(mix(),'mix_'+sys.argv[1],sys.argv[1])
