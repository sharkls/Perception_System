function(ns_add_activity target_name)
    set(options)
    set(one_value_args)
    set(multi_value_args SOURCES LINK_LIBS)
    cmake_parse_arguments(NSA "${options}" "${one_value_args}" "${multi_value_args}" ${ARGN})

    add_executable(${target_name} ${NSA_SOURCES})

    target_include_directories(${target_name} PRIVATE
        ${PROJECT_SOURCE_DIR}/include
    )

    target_link_libraries(${target_name} PRIVATE
        newsys_common
        newsys_base
        newsys_fastdds_api
        newsys_fastddsser
        newsys_protoser
        Threads::Threads
        ${NSA_LINK_LIBS}
    )
endfunction()
