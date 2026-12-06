import unittest, subprocess, tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
class QueuedGoAroundTest(unittest.TestCase):
    def test_real_consumer_guard_preserves_operator_command(self):
        source="""#include "src/modules/fw_mode_manager/runway_takeoff/Phase5GoAroundGuard.h"
#include <cassert>
int main(){using G=runwaytakeoff::Phase5GoAroundGuard;
assert(G::refuse(G::SOURCE_MARKER,false,true));
assert(!G::refuse(G::SOURCE_MARKER,false,false));
assert(!G::refuse(G::SOURCE_MARKER,true,true));
assert(!G::refuse(0.f,false,true));
assert(!G::refuse(0.f,true,true));}
"""
        with tempfile.TemporaryDirectory() as tmp:
            cpp=Path(tmp)/'guard.cpp';cpp.write_text(source);binary=Path(tmp)/'guard'
            subprocess.run(['g++','-std=c++17','-I',str(ROOT),str(cpp),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)
    def test_producer_and_real_consumer_use_same_phase5_only_marker(self):
        mission=(ROOT/'src/modules/navigator/mission.cpp').read_text()
        manager=(ROOT/'src/modules/fw_mode_manager/FixedWingModeManager.cpp').read_text()
        self.assertIn('cmd.param2 = runwaytakeoff::Phase5GoAroundGuard::SOURCE_MARKER;',mission)
        self.assertIn('Phase5GoAroundGuard::refuse(vehicle_command.param2,',manager)
        self.assertIn('vehicle_command.from_external, _flare_states.flaring)',manager)
if __name__=='__main__':unittest.main()
