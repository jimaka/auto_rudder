add_executable(ar_sim
    main.c
)
add_executable(ar_sim_board_suite main_stm32_all.c)
target_link_libraries(ar_sim_board_suite PRIVATE ar_headers)
target_link_libraries(ar_sim PRIVATE ar_headers)
add_library(ar_sim_stm32 STATIC main_stm32.c)
target_link_libraries(ar_sim_stm32 PUBLIC ar_headers)
target_include_directories(ar_sim_stm32 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(ar_sim_stm32 PRIVATE
    $<$<COMPILE_LANG_AND_ID:C,GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>)
if(AR_HAVE_LIB_M)
    target_link_libraries(ar_sim PRIVATE m)
    target_link_libraries(ar_sim_board_suite PRIVATE m)
    target_link_libraries(ar_sim_stm32 PUBLIC m)
endif()
# MMG 开环操纵性指标 CLI（交叉验证驱动器，独立于 ar_sim 主 CLI）
add_executable(ar_mmg_xcheck
    xcheck_mmg.c
)
target_link_libraries(ar_mmg_xcheck PRIVATE ar_headers)
if(AR_HAVE_LIB_M)
    target_link_libraries(ar_mmg_xcheck PRIVATE m)
endif()
# 不强制 -O2：优化等级由 CMAKE_BUILD_TYPE 决定，避免覆盖 Debug/ASan 构建
target_compile_options(ar_sim PRIVATE
    $<$<COMPILE_LANG_AND_ID:C,GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>)

# ar_sim 冒烟测试（依赖修复后的退出码语义：任一 FAIL → 非零退出）
if(AR_BUILD_TESTS)
    add_executable(ar_sim_stm32_compare test_stm32_sim.c)
    target_link_libraries(ar_sim_stm32_compare PRIVATE ar_sim_stm32)
    add_test(NAME sim_stm32_compare COMMAND ar_sim_stm32_compare)
    add_executable(ar_sim_metrics_fixture test_simulation_metrics.c)
    target_link_libraries(ar_sim_metrics_fixture PRIVATE ar_headers)
    if(AR_HAVE_LIB_M)
        target_link_libraries(ar_sim_metrics_fixture PRIVATE m)
    endif()
    add_executable(ar_sim_regressions test_simulator_regressions.c)
    target_link_libraries(ar_sim_regressions PRIVATE ar_headers)
    if(AR_HAVE_LIB_M)
        target_link_libraries(ar_sim_regressions PRIVATE m)
    endif()
    add_test(NAME sim_regressions COMMAND ar_sim_regressions)
    set_tests_properties(sim_regressions PROPERTIES TIMEOUT 120)
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    add_test(NAME sim_validation_regressions
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/tests/test_simulation_validation.py
                --sim $<TARGET_FILE:ar_sim> --fixture $<TARGET_FILE:ar_sim_metrics_fixture>)
    set_tests_properties(sim_validation_regressions PROPERTIES TIMEOUT 120 ENVIRONMENT "MPLBACKEND=Agg")
    add_test(NAME sim_all           COMMAND ar_sim --all)
    add_test(NAME sim_validate      COMMAND ar_sim --validate)
    add_test(NAME sim_ident         COMMAND ar_sim --ident)
    add_test(NAME sim_esc           COMMAND ar_sim --esc)
    add_test(NAME sim_trial         COMMAND ar_sim --trial)
    add_test(NAME sim_maneuver_zigzag COMMAND ar_sim --maneuver zigzag)
    add_test(NAME sim_mmg_validate  COMMAND ar_sim --plant mmg --validate)
    add_test(NAME sim_mmg_maneuver_zigzag COMMAND ar_sim --plant mmg --maneuver zigzag)
    set_tests_properties(sim_all sim_validate sim_ident sim_esc sim_trial sim_maneuver_zigzag
                         sim_mmg_validate sim_mmg_maneuver_zigzag
        PROPERTIES TIMEOUT 120)
endif()
