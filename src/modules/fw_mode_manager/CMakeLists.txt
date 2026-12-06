############################################################################
#
#   Copyright (c) 2015-2025 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

add_subdirectory(launchdetection)
add_subdirectory(runway_takeoff)

set(POSCONTROL_DEPENDENCIES
	launchdetection
	npfg
	runway_takeoff
	SlewRate
	tecs
	motion_planning
	performance_model
	Sticks
)

if(CONFIG_FIGURE_OF_EIGHT)
	add_subdirectory(figure_eight)
	set(POSCONTROL_DEPENDENCIES
		${POSCONTROL_DEPENDENCIES}
		figure_eight
	)
endif()



px4_add_module(
	MODULE modules__fw_mode_manager
	MAIN fw_mode_manager
	SRCS
		FixedWingModeManager.cpp
		FixedWingModeManager.hpp
		ControllerConfigurationHandler.cpp
		ControllerConfigurationHandler.hpp
	DEPENDS
		${POSCONTROL_DEPENDENCIES}
	)

# The Phase 5 ground release with *both* of its modules running: `commander_main()` on its own task and
# `fw_mode_manager_main()` on `wq:nav_and_controllers`, over the real topics, so the reply that opens the
# takeoff roll is the one Commander really publishes rather than one the harness published for it. A
# functional test because the property is the pair's -- each module's own suite has to fake the other
# side, and R4's finding is precisely that the two were never scheduled against each other.
px4_add_functional_gtest(SRC Phase5ReleaseOrderingTest.cpp LINKLIBS modules__fw_mode_manager modules__commander)
