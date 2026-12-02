# HPM6E80 板级工程：servo_hub 移植
#
# 只负责把便携层与 Board/ + SDK 板级包链接起来；总线在 SERVO_BUS 选择。

cmake_minimum_required(VERSION 3.20)

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/hpm-project.cmake")

if("${HPM_BUILD_TYPE}" STREQUAL "")
    set(HPM_BUILD_TYPE flash_xip)
endif()

# HPM SDK 的功能开关必须在 find_package 之前设好。
set(CONFIG_HPM_ADC_V2 1)

# HPM6E80 有单精度硬件浮点，必须使用 rv32imafc + ilp32f。
set(RV_ABI "ilp32f")
set(RV_ARCH "rv32imafc")

# Reserve >=2MiB for SII, historic calibration records and parameter KV.
if(NOT HPM_BUILD_TYPE STREQUAL "flash_xip")
    message(FATAL_ERROR "HPM6E80 storage requires the verified flash_xip layout")
endif()
file(READ "$ENV{HPM_SDK_BASE}/soc/HPM6E00/HPM6E80/toolchains/gcc/flash_xip.ld" SERVO_LD)
string(REPLACE "LENGTH = _flash_size" "LENGTH = 0x200000" SERVO_LD "${SERVO_LD}")
# Place hot 20kHz/10kHz control, encoder, and app state-machine code in zero-wait ILM (.fast)
set(SERVO_ILM_OBJS "nx*.o* *motor_ctl_*.obj *pos_speed_ctl_pip*.obj *speed_obs_pll*.obj *current_ctl_loop_task*.obj *motor_pos_sensor*.obj *encoder_mt6816*.obj *drv_encoder*.obj *app_status_check*.obj *app_scheduler*.obj *cia402_*.obj *bsp_api*.obj *board.c.obj")
string(REPLACE "*(EXCLUDE_FILE (nx*.o*) .text*)" "*(EXCLUDE_FILE (${SERVO_ILM_OBJS}) .text*)" SERVO_LD "${SERVO_LD}")
string(REPLACE "nx*.o*(.text)" "        *(.text.isr_*) *motor_ctl_*.obj(.text .text*) *pos_speed_ctl_pip*.obj(.text .text*) *speed_obs_pll*.obj(.text .text*) *current_ctl_loop_task*.obj(.text .text*) *motor_pos_sensor*.obj(.text .text*) *encoder_mt6816*.obj(.text .text*) *drv_encoder*.obj(.text .text*) *app_status_check*.obj(.text .text*) *app_scheduler*.obj(.text .text*) *cia402_*.obj(.text .text*) *bsp_api*.obj(.text .text*) *board.c.obj(.text .text*)\n        nx*.o*(.text)" SERVO_LD "${SERVO_LD}")
set(CUSTOM_GCC_LINKER_FILE "${CMAKE_CURRENT_BINARY_DIR}/servo_flash_xip.ld")
file(WRITE "${CUSTOM_GCC_LINKER_FILE}" "${SERVO_LD}")
find_package(hpm-sdk REQUIRED HINTS $ENV{HPM_SDK_BASE})

project(servo_hub_hpm6e80)

set(SERVO_BUS "ETHERCAT" CACHE STRING "Servo bus: ETHERCAT, CAN_CIA402, CANOPEN_CIA402, CANFD_CUSTOM")
set_property(CACHE SERVO_BUS PROPERTY STRINGS ETHERCAT CAN_CIA402 CANOPEN_CIA402 CANFD_CUSTOM)
if(SERVO_BUS STREQUAL "ETHERCAT")
    set(SERVO_MINOR 3)
elseif(SERVO_BUS STREQUAL "CAN_CIA402")
    set(SERVO_MINOR 0)
elseif(SERVO_BUS STREQUAL "CAN_ENCOS")
    message(FATAL_ERROR "SERVO_BUS=CAN_ENCOS is unsupported: the ENCOS transport has no implementation")
elseif(SERVO_BUS STREQUAL "CANOPEN_CIA402")
    set(SERVO_MINOR 2)
elseif(SERVO_BUS STREQUAL "CANFD_CUSTOM")
    set(SERVO_MINOR 4)
else()
    message(FATAL_ERROR "Unknown SERVO_BUS='${SERVO_BUS}'")
endif()
option(SERVO_CAN_PASSTHROUGH "Send MAVLink on J8 CAN FD. Same switch as Y01 IS_USE_CAN_PASSTHROUGH." OFF)
if(SERVO_CAN_PASSTHROUGH AND SERVO_BUS STREQUAL "ETHERCAT")
    message(FATAL_ERROR "SERVO_CAN_PASSTHROUGH applies to a CAN bus")
endif()
# 默认开启旧同 ID 应答以兼容原工程 Y01；需要分离请求/应答 ID 时显式设为 OFF。
option(SERVO_CAN_LEGACY_SAME_ID "CAN_CIA402 compatibility: request/reply share one ID (nodes 0..0x7FF)" ON)

# 0 preserves Y01 timing; an explicit data rate is useful with CAN FD peers.
set(SERVO_CANFD_DATA_BITRATE "0" CACHE STRING "CAN FD data bitrate: 0 follows nominal, 1000000, 2000000")
set_property(CACHE SERVO_CANFD_DATA_BITRATE PROPERTY STRINGS 0 1000000 2000000)
if(NOT SERVO_CANFD_DATA_BITRATE MATCHES "^(0|1000000|2000000)$")
    message(FATAL_ERROR "SERVO_CANFD_DATA_BITRATE must be 0, 1000000 or 2000000")
endif()
sdk_compile_definitions(-DSERVO_CANFD_DATA_BITRATE=${SERVO_CANFD_DATA_BITRATE})

# 1: 普通 CAN_CIA402 默认独立请求/应答 ID；其他总线或显式 LegacySameId 为 0。
if(SERVO_BUS STREQUAL "CAN_CIA402" AND NOT SERVO_CAN_LEGACY_SAME_ID)
    sdk_compile_definitions(-DSERVO_CAN_SPLIT_REPLY=1)
else()
    sdk_compile_definitions(-DSERVO_CAN_SPLIT_REPLY=0)
endif()

set(SERVO_ROOT "${CMAKE_CURRENT_LIST_DIR}/../..")

sdk_compile_definitions(-DBOARD_SERVO_HPM6E80=1)
sdk_compile_options("-O2")
sdk_ld_options("-lm")

# --- 便携层 ---------------------------------------------------------------
sdk_inc("${SERVO_ROOT}/app")
sdk_inc("${SERVO_ROOT}/app/Identify")
sdk_inc("${SERVO_ROOT}/board_public")
sdk_inc("${SERVO_ROOT}/common/math_lib")
sdk_inc("${SERVO_ROOT}/common/ring_buff")
sdk_inc("${SERVO_ROOT}/common/software_scope")
sdk_inc("${SERVO_ROOT}/common/unit_conversion")
sdk_inc("${SERVO_ROOT}/communication/callback/mavlink")
sdk_inc("${SERVO_ROOT}/communication/protocol")
sdk_inc("${SERVO_ROOT}/communication/protocol/mavlink/servo_hub_database")
sdk_inc("${SERVO_ROOT}/communication/protocol/CiA402/PDS_FSA")
sdk_inc("${SERVO_ROOT}/communication/callback/cia402_od")
sdk_inc("${SERVO_ROOT}/database")
sdk_inc("${SERVO_ROOT}/motor_control")
sdk_inc("${SERVO_ROOT}/simulink_code_gen")

file(GLOB PORTABLE_SRC
    "${SERVO_ROOT}/app/*.c"
    "${SERVO_ROOT}/app/Identify/*.c"
    "${SERVO_ROOT}/common/ring_buff/*.c"
    "${SERVO_ROOT}/common/software_scope/*.c"
    "${SERVO_ROOT}/common/unit_conversion/*.c"
    "${SERVO_ROOT}/database/*.c"
    "${SERVO_ROOT}/motor_control/*.c"
    "${SERVO_ROOT}/simulink_code_gen/*.c"
    "${SERVO_ROOT}/communication/callback/mavlink/*.c"
)
foreach(src ${PORTABLE_SRC})
    sdk_src(${src})
endforeach()

# Existing FlashDB KV engine and the board FAL NOR port.
sdk_inc("${SERVO_ROOT}/board_public/flash_db/inc")
sdk_inc("${SERVO_ROOT}/board_public/flash_db/port/fal/inc")
foreach(src fdb.c fdb_kvdb.c fdb_utils.c)
    sdk_src("${SERVO_ROOT}/board_public/flash_db/src/${src}")
endforeach()
foreach(src fal.c fal_flash.c fal_partition.c)
    sdk_src("${SERVO_ROOT}/board_public/flash_db/port/fal/src/${src}")
endforeach()

# --- 本板 ---------------------------------------------------------------
sdk_inc(Board)
sdk_inc(Application)
sdk_src(Board/bsp_store.c)
sdk_src(Board/board.c)
sdk_src(Board/bsp_api.c)
sdk_src(Board/servo_math_port.c)
sdk_src(Application/servo_bringup.c)
sdk_src(Application/servo_console.c)
sdk_src(Application/servo_host.c)
sdk_src(Application/servo_storage.c)
sdk_src(Board/system_timer.c)
sdk_src(Board/drv_encoder.c)
sdk_src(Board/encoder_mt6816.c)
sdk_app_src(Board/main.c)

# --- CiA402 共用对象字典 / PDS_FSA ----------------------------------------
sdk_src("${SERVO_ROOT}/communication/callback/cia402_od/Cia402_ObjectDictionary_Callback.c")
sdk_src("${SERVO_ROOT}/communication/callback/cia402_od/Cia402_ObjectDictionary_Variable.c")
sdk_src("${SERVO_ROOT}/communication/protocol/CiA402/PDS_FSA/cia402_fsm.c")
sdk_src("${SERVO_ROOT}/communication/protocol/CiA402/PDS_FSA/cia402_statusword.c")
sdk_src("${SERVO_ROOT}/communication/protocol/CiA402/PDS_FSA/cia402_error_code.c")

if(SERVO_BUS STREQUAL "ETHERCAT")
    sdk_compile_definitions(-DCONFIG_SERVO_ETHERCAT=1)
    sdk_compile_definitions(-DMINOR_VERSION=3)

    set(ECAT_SRC "${SERVO_ROOT}/communication/protocol/EtherCAT_LAN925x/Src")
    set(HPM_ECAT_PORT "${HPM_SDK_BASE}/samples/ethercat/port")
    sdk_inc("${ECAT_SRC}")
    sdk_inc("${HPM_ECAT_PORT}")

    sdk_src("${ECAT_SRC}/ecatappl.c")
    sdk_src("${ECAT_SRC}/ecatslv.c")
    sdk_src("${ECAT_SRC}/ecatcoe.c")
    sdk_src("${ECAT_SRC}/coeappl.c")
    sdk_src("${ECAT_SRC}/mailbox.c")
    sdk_src("${ECAT_SRC}/objdef.c")
    sdk_src("${ECAT_SRC}/sdoserv.c")
    sdk_src("${ECAT_SRC}/emcy.c")
    sdk_src("${ECAT_SRC}/ecateoe.c")
    sdk_src("${ECAT_SRC}/eoeappl.c")
    sdk_src("${ECAT_SRC}/ecatfoe.c")
    sdk_src("${ECAT_SRC}/foeappl.c")
    sdk_src("${ECAT_SRC}/bootmode.c")
    sdk_src("${SERVO_ROOT}/communication/protocol/EtherCAT_LAN925x/ecat_app.c")

    sdk_inc("${SERVO_ROOT}/communication/callback/ethercat")
    sdk_src("${SERVO_ROOT}/communication/callback/ethercat/ecat_callback.c")

    sdk_src(Board/hpm_ecat_hw.c)
    sdk_src("${HPM_ECAT_PORT}/hpm_ecat_phy.c")
    sdk_src(Board/hpm_ecat_e2p_emulation.c)
    sdk_src(Board/ecat_eeprom.c)

    sdk_compile_definitions(-DESC_EEPROM_EMULATION=1)
    sdk_compile_definitions(-DECAT_EEPROM_EMULATION=1)
    sdk_compile_definitions(-DCONFIG_HPM_ESC=1)
    sdk_compile_definitions(-DUSE_DEFAULT_MAIN=0)

    set(HPM_EEPROM_EMU "${HPM_SDK_BASE}/components/eeprom_emulation")
    sdk_inc("${HPM_EEPROM_EMU}")
    sdk_inc("${HPM_EEPROM_EMU}/port")
    sdk_src("${HPM_EEPROM_EMU}/eeprom_emulation.c")
    sdk_src("${HPM_EEPROM_EMU}/port/hpm_nor_flash.c")
else()
    sdk_compile_definitions(-DCONFIG_SERVO_CAN=1)
    sdk_compile_definitions(-DMINOR_VERSION=${SERVO_MINOR})
    if(SERVO_CAN_PASSTHROUGH)
        sdk_compile_definitions(-DIS_USE_CAN_PASSTHROUGH=1)
    endif()

    sdk_src("${SERVO_ROOT}/communication/callback/cia402_od/master_cia402_callback.c")
    sdk_src(Board/bsp_can.c)
    sdk_src(Application/servo_can.c)

    if(SERVO_BUS STREQUAL "CANOPEN_CIA402")
        sdk_inc("${SERVO_ROOT}/communication/protocol/CANopen")
        sdk_inc("${SERVO_ROOT}/communication/protocol/CANopen/inc")
        sdk_inc("${SERVO_ROOT}/communication/protocol/CANopen/inc/hw_cm7")
        sdk_inc("${SERVO_ROOT}/communication/protocol/CANopen/SlaveOD")
        sdk_inc("${SERVO_ROOT}/communication/callback/canopen")
        foreach(src dcf.c emcy.c lifegrd.c lss.c nmtMaster.c nmtSlave.c objacces.c pdo.c sdo.c states.c sync.c timer.c)
            sdk_src("${SERVO_ROOT}/communication/protocol/CANopen/src/${src}")
        endforeach()
        sdk_src("${SERVO_ROOT}/communication/protocol/CANopen/SlaveOD/SlaveOD.c")
        sdk_src("${SERVO_ROOT}/communication/callback/canopen/canopen_callback.c")
    endif()
endif()

generate_ide_projects()
