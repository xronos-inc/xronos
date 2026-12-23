# Compiler warnings for the Xronos targets. lib and its installed package both
# include this module. A project that adds lib from source or finds its package
# can therefore call xronos_target_warnings.
include_guard(GLOBAL)

# -Werror fails the build on any warning, so XRONOS_STRICT_WARNINGS defaults to
# on only when the top-level project is an Xronos project. The first option()
# call for a cache variable sets its default. An Xronos project that adds lib
# therefore declares the option with the same default before adding lib. A
# build that includes an Xronos project as a subproject, such as through
# FetchContent, compiles with -Wall alone by default.
option(XRONOS_STRICT_WARNINGS "Enable strict warnings and treat them as errors" ${PROJECT_IS_TOP_LEVEL})

# Adds the Xronos warning options to <target> as PRIVATE compile options. The
# strict warnings apply when XRONOS_STRICT_WARNINGS is on.
function(xronos_target_warnings target)
  target_compile_options(${target} PRIVATE -Wall
    $<$<BOOL:${XRONOS_STRICT_WARNINGS}>:-Wextra -Wextra-semi -Wshadow -Wconversion -Wsign-conversion -pedantic -Werror>)
endfunction()
