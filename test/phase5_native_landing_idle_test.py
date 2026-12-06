"""Execute Phase5 native LAND zero-throttle gate boundaries; no flight runtime."""
from pathlib import Path
import subprocess
import tempfile
import unittest

DRIVER = '#include "Phase5NativeLandingIdle.hpp"\n#include <cassert>\nusing namespace phase5_native_idle;\nint main(){\n Inputs b{}; b.native_zero_request=b.armed=b.automatic=b.land_detected=true;\n b.record_valid=b.rollout_enabled=b.rollout_active=b.rollout_landed=true;\n b.armed_time=1000000;b.record_arm_time=1001000;b.record_timestamp=3000000;\n b.record_boot=b.rollout_boot=5;b.record_session=b.rollout_session=2;\n b.rollout_timestamp=b.land_timestamp=b.configuration_timestamp=3000000;\n b.landed_transition=2000000;assert(allowed(b,3000100));\n for(int n=0;n<21;n++){auto i=b;\n switch(n){case 0:i.native_zero_request=false;break;case 1:i.armed=false;break;\n case 2:i.automatic=false;break;case 3:i.land_detected=false;break;\n case 4:i.record_valid=false;break;case 5:i.rollout_enabled=false;break;\n case 6:i.rollout_active=false;break;case 7:i.rollout_landed=false;break;\n case 8:i.record_boot=0;break;case 9:i.record_session=0;break;\n case 10:i.rollout_boot++;break;case 11:i.rollout_session++;break;\n case 12:i.record_arm_time=999000;break;case 13:i.landed_transition=0;break;\n case 14:i.record_timestamp=2000000;break;case 15:i.rollout_timestamp=2000000;break;\n case 16:i.land_timestamp=1400000;break;case 17:i.configuration_timestamp=1400000;break;\n case 18:i.configuration_timestamp=4000000;break;case 19:i.landed_transition=4000000;break;\n case 20:i.armed_time=0;break;}\n assert(!allowed(i,3000100));}\n assert(!allowed(b,4600000)); // paused publisher cannot retain authority\n}\n'

class NativeLandingIdleTest(unittest.TestCase):
    def test_explicit_native_zero_and_current_landed_flight_are_required(self):
        source = Path(__file__).resolve().parents[1] / "src/modules/fw_lateral_longitudinal_control"
        with tempfile.TemporaryDirectory() as td:
            driver = Path(td)/"driver.cpp"; driver.write_text(DRIVER)
            binary = Path(td)/"driver"
            subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-Werror",
                            "-I",str(source),str(driver),"-o",str(binary)],check=True)
            subprocess.run([str(binary)],check=True)

if __name__ == "__main__": unittest.main()
