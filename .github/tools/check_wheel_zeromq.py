"""Check that the controller library in the wheels has ZeroMQ, as CMake skips it without an error if it does not find it"""

import glob
import sys
import zipfile

# An error message of the static ZeroMQ library
TEXT = b"Operation cannot be accomplished in current state"

wheels = glob.glob("wheelhouse/*.whl")
missing = [w for w in wheels if TEXT not in zipfile.ZipFile(w).read("rosco/lib/libdiscon.dll")]
print("Wheels:", *wheels, sep="\n  ")
if missing or not wheels:
    sys.exit("::error::No ZeroMQ in " + (", ".join(missing) or "wheelhouse, which has no wheels"))
