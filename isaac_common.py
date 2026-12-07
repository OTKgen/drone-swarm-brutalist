"""isaac_common.py - Funcoes usadas pelos scripts do Isaac Sim (nenhum import omni no topo, entao da para testar sem Isaac)."""


def parse_fail(text):
    """'1@5' -> (1, 5.0, False);  '2@8:queda' -> (2, 8.0, True).  Levanta ValueError se estiver mal escrito."""
    try:
        head, _, mode = text.partition(":")
        idx, _, t = head.partition("@")
        if mode not in ("", "queda", "paira"):
            raise ValueError
        return int(idx), float(t), mode == "queda"
    except ValueError:
        raise ValueError(f"--fail '{text}': use INDICE@TEMPO ou INDICE@TEMPO:queda (ex.: 1@5  ou  2@8:queda)") from None


def parse_point(text):
    try:
        p = tuple(float(c) for c in text.split(","))
        if len(p) != 3:
            raise ValueError
        return p
    except ValueError:
        raise ValueError(f"'{text}': use x,y,z (ex.: 17,3,4)") from None


def set_camera(eye=(-14.0, -12.0, 14.0), target=(10.0, 10.0, 2.0)):
    """Posiciona a camera para ver a cena inteira. Tenta APIs conhecidas; se nenhuma existir nesta
    versao do Isaac Sim, so avisa (a cena funciona do mesmo jeito)."""
    err = None
    try:
        from isaacsim.core.utils.viewports import set_camera_view
        import numpy as np
        set_camera_view(eye=np.array(eye), target=np.array(target))
        return
    except Exception as e1:  # noqa: BLE001
        err = e1
    try:
        from omni.kit.viewport.utility import get_active_viewport
        from omni.kit.viewport.utility.camera_state import ViewportCameraState
        vp = get_active_viewport()
        if vp is not None:
            ViewportCameraState(str(vp.camera_path), vp).set_position_world(eye, True)
            ViewportCameraState(str(vp.camera_path), vp).set_target_world(target, True)
            return
    except Exception as e2:  # noqa: BLE001
        err = e2
    print(f"[aviso] nao consegui posicionar a camera ({err}); use a camera padrao.")
