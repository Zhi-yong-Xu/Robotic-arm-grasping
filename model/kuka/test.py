import mujoco
try:
    m = mujoco.MjModel.from_xml_path("iiwa14.xml")
    print("✅ 编译通过")
    print("nbody =", m.nbody)      # 原 iiwa 是 8，加了相机应为 9
    print("ngeom =", m.ngeom)      # 应比原来多 9 个左右
    print("ncam  =", m.ncam)       # 应为 1（wrist_cam）
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(m.nbody)]
    print("bodies =", names)
except Exception as e:
    print("❌ 编译失败：", e)