# ---------------------------------------------------------------------- #
#                                                                        #
#  Copyright (C) 2025                                                    #
#  Illini RoboMaster @ University of Illinois at Urbana-Champaign.       #
#                                                                        #
#  This program is free software: you can redistribute it and/or modify  #
#  it under the terms of the GNU General Public License as published by  #
#  the Free Software Foundation, either version 3 of the License, or     #
#  (at your option) any later version.                                   #
#                                                                        #
#  This program is distributed in the hope that it will be useful,       #
#  but WITHOUT ANY WARRANTY; without even the implied warranty of        #
#  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the         #
#  GNU General Public License for more details.                          #
#                                                                        #
#  You should have received a copy of the GNU General Public License     #
#  along with this program. If not, see <http://www.gnu.org/licenses/>.  #
#                                                                        #
# ---------------------------------------------------------------------- #

project(vehicle_omni ASM C CXX)

irm_add_arm_executable(dm3519_201_diag
    TARGET DM_MC_02
    SOURCES dm3519_201_diag.cc)

irm_add_arm_executable(chassis_turn_count
    TARGET DM_MC_02
    SOURCES chassis_turn_count.cc)

irm_add_arm_executable(chassis_wheel_test
    TARGET DM_MC_02
    SOURCES chassis_wheel_test.cc)

irm_add_arm_executable(${PROJECT_NAME}
    TARGET DJI_Board_TypeC
    SOURCES main.cc)

irm_add_arm_executable(${PROJECT_NAME}_mc02
    TARGET DM_MC_02
    SOURCES main_mc02.cc)

irm_add_arm_executable(eoh_infant
    TARGET DM_MC_02
    SOURCES eoh_mc02.cc)

# Same firmware with only the gimbal (yaw 6020 + pitch 4310) driven: chassis,
# flywheels and feeder get zero current and spin is disabled. For bench and
# vision tests.
irm_add_arm_executable(eoh_gimbal_only
    TARGET DM_MC_02
    SOURCES eoh_mc02.cc)
target_compile_definitions(eoh_gimbal_only.elf PRIVATE OMNI_GIMBAL_ONLY=1)

irm_add_arm_executable(dbus_keymouse_mc02
    TARGET DM_MC_02
    SOURCES dbus_keymouse_mc02.cc)
