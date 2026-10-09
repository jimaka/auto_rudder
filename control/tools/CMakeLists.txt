add_executable(ar_tuner_debug
    tuner_debug_cli.c
)
target_link_libraries(ar_tuner_debug PRIVATE ar_headers)
if(AR_HAVE_LIB_M)
    target_link_libraries(ar_tuner_debug PRIVATE m)
endif()
target_compile_options(ar_tuner_debug PRIVATE
    $<$<COMPILE_LANG_AND_ID:C,GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>)
