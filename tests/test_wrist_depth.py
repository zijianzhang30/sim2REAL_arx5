import numpy as np
import pytest
from harnesses.biforge.wrist_depth import register_static, SERIALS


def test_wrist_optical_z():
    pytest.importorskip("cv2")
    intr=dict(K=[[410,0,420],[0,410,240],[0,0,1]],D=[0.]*8,model="BROWN_CONRADY_K6")
    p=dict(serial=SERIALS["left"], side="left", color=intr, depth=intr, scale_mm=.1,
           R=np.eye(3), t_mm=[0,0,0],depth_system_s=123.)
    rgb=np.zeros((480,848,3),np.uint8)
    raw=np.zeros((480,848),np.uint16)
    raw[240,420:423]=[2000,65535,1000]
    v=register_static("left",p,rgb,raw)
    assert v.source.endswith("static_only")
    assert np.isnan(v.depth[240,421]) and np.isfinite(v.depth).sum()==2
    assert np.allclose(v.camera.back_project((240,420),v.depth[240,420]),[0,0,.2])
    with pytest.raises(ValueError):
        register_static("right",p,rgb,raw)
    with pytest.raises(ValueError):
        register_static("left",dict(p, scale_mm=np.nan),rgb,raw)
    with pytest.raises(ValueError):
        register_static("left",p,rgb,np.zeros_like(raw))
