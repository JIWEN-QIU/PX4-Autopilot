"""Compile real geometry: bounded near-zero jitter, signed evidence, all old guards."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
PX4 = ROOT / "PX4-Autopilot"
RUNWAY = PX4 / "src/modules/fw_mode_manager/runway_takeoff"
DRIVER = r'''
#define main geometry_baseline_main
#include "phase5_landing_geometry_snapshot_harness.cpp"
#undef main
int main()
{
    const int baseline = geometry_baseline_main();
    struct Case {const char *name; double delta; double minimum; bool valid; uint8_t reason;};
    const Case cases[] = {
      {"zero",0.,0.,true,0},
      {"positive",0.05,0.,true,0},
      {"negative_5cm",-0.05,0.,true,0},
      {"inside_10cm",-0.099,0.,true,0},
      {"outside_10cm",-0.101,0.,false,LandingGeometry::REASON_PROJECTION_NOT_BACKWARD},
      {"backward_1m",-1.,0.,false,LandingGeometry::REASON_PROJECTION_NOT_BACKWARD},
      {"zero_with_positive_minimum",0.,1.,false,LandingGeometry::REASON_PROJECTION_TOO_SHORT},
      {"negative_with_positive_minimum",-0.05,1.,false,LandingGeometry::REASON_PROJECTION_TOO_SHORT},
      {"positive_below_minimum",0.05,1.,false,LandingGeometry::REASON_PROJECTION_TOO_SHORT}
    };
    for (const auto &c : cases) {
        Rig rig = makeRig(0.,kLoiterRadiusM,128.,0.,128.+c.delta,0.);
        rig.limits.minimum_separation_m=c.minimum;
        auto result=run(rig);
        char name[120]; std::snprintf(name,sizeof(name),"tolerance_%s",c.name);
        expectTrue(name,result.valid==c.valid && (c.valid || result.reason==c.reason));
        if(c.valid) {
            double raw=static_cast<double>(rig.session.handoff.local_x_m)-rig.session.pre_arm.local_x_m;
            std::snprintf(name,sizeof(name),"signed_measurement_%s",c.name);
            expectNear(name,result.along_track_m,raw,1e-9);
            std::snprintf(name,sizeof(name),"perpendicular_foot_%s",c.name);
            expectNear(name,result.land_local.north_m,rig.session.pre_arm.local_x_m,1e-9);
            std::snprintf(name,sizeof(name),"approach_nonzero_%s",c.name);
            expectTrue(name,std::isfinite(result.tangent_local.north_m) && result.land_local.north_m-result.tangent_local.north_m>0.);
        }
    }
    std::printf("TOLERANCE_SUMMARY checks=%d failures=%d\n",g_checks,g_failures);
    return baseline || g_failures ? 1 : 0;
}
'''

class ProjectionToleranceTest(unittest.TestCase):
    def test_bounded_tolerance_and_original_geometry_guards(self):
        with tempfile.TemporaryDirectory(prefix="p5_projection_tolerance_") as td:
            source=Path(td)/"driver.cpp";binary=Path(td)/"test"
            source.write_text(DRIVER)
            cmd=["g++","-std=gnu++17","-O1","-Wall","-Wextra","-Werror",
                 "-I",str(RUNWAY),"-I",str(PX4/"test"),str(source),
                 str(RUNWAY/"LandingGeometry.cpp"),str(RUNWAY/"LandingSession.cpp"),"-o",str(binary)]
            compiled=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=60)
            self.assertEqual(compiled.returncode,0,compiled.stdout.decode())
            result=subprocess.run([str(binary)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=30)
            output=result.stdout.decode()
            print(output)
            self.assertEqual(result.returncode,0,output)
            self.assertIn("CHECK tolerance_negative_5cm PASS",output)
            self.assertIn("CHECK tolerance_outside_10cm PASS",output)
            self.assertNotIn(" FAIL ",output)

if __name__=="__main__":
    unittest.main()
