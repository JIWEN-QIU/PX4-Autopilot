"""Execute the real arbiter: Phase5 pre-contact LAND neutrality and isolation."""
from pathlib import Path
import subprocess
import tempfile
import unittest

class PrelandingNeutralTest(unittest.TestCase):
    def test_production_arbiter_boundaries(self):
        root = Path(__file__).resolve().parents[1]
        src = root / "src/modules/fw_mode_manager/runway_takeoff"
        code = r'''#include "Phase5Rollout.h"
#include <cassert>
#include <cmath>
using R = runwaytakeoff::Phase5Rollout;
int main() {
 R::Inputs base{};
 base.enabled=true; base.armed=true; base.auto_enabled=true;
 base.session_valid=true; base.session_matches=true; base.session_key=7;
 base.landed=false; base.prelanding_neutral=true; base.publisher=R::PUBLISHER_LANDING;
 R::State state{};
 // Repeated publication keeps neutral present for asynchronous consumption, never vision.
 for (unsigned n=1;n<=200;n++) {
  auto v=R::evaluate(base,n*20000,state);
  assert(v.authoritative && v.wheel_neutral && !v.wheel_enabled);
  assert(!v.vision_authority && !v.disarm_ready && std::isnan(v.wheel_heading_rad));
  assert(v.owner==R::OWNER_PRELAND_NEUTRAL);
  assert(R::arbiterOwnsWheelContent(v,base.publisher));
  assert(!R::wheelPublishAllowed(v,base.publisher)); // native LAND remains sole publisher
 }
 for (unsigned n=0;n<9;n++) {
  auto i=base;
  if(n==0) i.enabled=false;
  if(n==1) i.armed=false;
  if(n==2) i.auto_enabled=false;
  if(n==3) i.session_valid=false;
  if(n==4) i.session_matches=false;
  if(n==5) i.manual_override=true;
  if(n==6) i.prelanding_neutral=false;
  if(n==7) i.publisher=R::PUBLISHER_TAKEOFF;
  if(n==8) i.publisher=R::PUBLISHER_NONE;
  R::State s{}; auto v=R::evaluate(i,5000000,s);
  assert(!v.authoritative && !v.wheel_neutral && !v.vision_authority);
 }
 base.landed=true;
 R::State landed{}; auto v=R::evaluate(base,6000000,landed);
 assert(v.authoritative && !v.wheel_neutral && !v.vision_authority);
 assert(v.owner==R::OWNER_NATIVE); // original post-landed evidence policy takes over
}
'''
        with tempfile.TemporaryDirectory() as td:
            driver=Path(td)/"driver.cpp"; driver.write_text(code)
            exe=Path(td)/"driver"
            subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-Werror","-I",str(src),
                            str(driver),str(src/"Phase5Rollout.cpp"),"-o",str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

if __name__ == "__main__": unittest.main()
