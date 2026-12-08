if(NOT DEFINED CLANG)
  find_program(CLANG NAMES clang REQUIRED)
endif()
if(NOT DEFINED SOURCE OR NOT DEFINED OUTPUT)
  message(FATAL_ERROR "Specify -DSOURCE=source.c and -DOUTPUT=program.wasm")
endif()
set(guest_sources "${SOURCE}")
if(ROBOT_USE_CRT)
  list(APPEND guest_sources "${CMAKE_CURRENT_LIST_DIR}/crt.c")
  # Keep Clang/LLD from emitting a function table for the CRT build.
  set(guest_crt_flags -flto)
endif()
execute_process(
  COMMAND "${CLANG}" --target=wasm32-unknown-unknown -std=c11 -O1
    -ffreestanding -fno-builtin -fno-jump-tables -nostdlib -mno-bulk-memory -mno-sign-ext
    -Xclang -disable-red-zone
    ${guest_crt_flags}
    -I "${CMAKE_CURRENT_LIST_DIR}" -I "${CMAKE_CURRENT_LIST_DIR}/../../include"
    -Wl,--no-entry -Wl,--export=robot_main_v1 -Wl,--export-if-defined=robot_irq_v1 -Wl,--strip-all
    -Wl,-z,stack-size=4096 -Wl,--initial-memory=65536
    ${guest_sources} -o "${OUTPUT}"
  COMMAND_ERROR_IS_FATAL ANY)

