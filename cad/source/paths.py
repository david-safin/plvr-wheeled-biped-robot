"""Where the CAD scripts read and write. Everything generated lands in cad/build (not committed)."""
import os, shutil

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.normpath(os.path.join(HERE, "..", "build"))
for d in ("data", "out/body", "out/stand", "print", "plvr/PLVR_Print_Files/1_Silver", "plvr/PLVR_Print_Files/2_Azure"):
    os.makedirs(os.path.join(WORK, d), exist_ok=True)
for src, dst in (("HipLinkage_V1.step", "hip.step"), ("KneeLinkage_V1.step", "knee.step")):
    if not os.path.exists(os.path.join(WORK, "data", dst)):
        shutil.copy(os.path.join(HERE, "inputs", src), os.path.join(WORK, "data", dst))
