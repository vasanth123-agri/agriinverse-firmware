Import("env")
import os

lib_dir = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"), "RadioHead")
bad_files = ["RH_ASK.cpp", "RH_CC110.cpp", "RH_NRF24.cpp", "RH_NRF905.cpp", "RH_E32.cpp"]

for f in bad_files:
    path = os.path.join(lib_dir, f)
    if os.path.exists(path):
        os.remove(path)
        print(f"[fix_radiohead] removed unused driver: {f}")