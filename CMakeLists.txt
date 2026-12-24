cmake_minimum_required(VERSION 3.28)

# A Release build unless another is asked for.  This must come before project(),
# which with MSVC would otherwise make it a Debug build.
get_property(_spectro_multi_config GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(NOT _spectro_multi_config AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
    set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
endif()

project(spectrogram
    VERSION 0.1.0
    DESCRIPTION "Real-time 3D RF spectrogram waterfall (Vulkan + bladeRF / RTL-SDR)"
    LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)  # no C++20 modules here; skips a scan of every source file
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(SPECTRO_BUILD_GUI     "Build the Vulkan user interface (OFF: headless diagnostics only)" ON)
option(SPECTRO_WITH_BLADERF  "Support bladeRF hardware (OFF: simulator and file playback only)" ON)
option(SPECTRO_WITH_RTLSDR   "Support RTL-SDR dongles, if librtlsdr is installed" ON)
option(SPECTRO_WITH_AUDIO    "Play FM audio (needs the user interface; fetches miniaudio)" ON)
option(SPECTRO_WITH_MBELIB   "Decode DMR voice with mbelib-neo (fetched; GPL-2.0-or-later, patented codec: see README)" OFF)
option(SPECTRO_WITH_WHISPER  "Transcribe the decoded voice with whisper.cpp (fetched; MIT; needs a model: see README)" OFF)
option(SPECTRO_WHISPER_CUDA  "Run whisper.cpp on an NVIDIA GPU with CUDA (Linux and Windows; needs the CUDA Toolkit: see README)" OFF)
option(SPECTRO_WHISPER_VULKAN "Run whisper.cpp on a GPU through Vulkan (Linux and Windows; needs glslc and the SPIR-V headers: see README)" OFF)
option(SPECTRO_BUILD_TESTS   "Build the unit tests" ON)
option(SPECTRO_NATIVE_ARCH   "Optimise for the CPU of the build machine (-march=native)" ON)
option(SPECTRO_FETCH_MISSING "Download build dependencies that are not installed system-wide" ON)
option(SPECTRO_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

if(MSVC)
    # Read every source file, the fetched ones too, as UTF-8 rather than in the
    # system's code page.
    add_compile_options("$<$<COMPILE_LANGUAGE:C,CXX>:/utf-8>")
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(Dependencies)

# ---------------------------------------------------------------------------
# Compiler flags shared by all first-party targets
# ---------------------------------------------------------------------------
add_library(spectro_flags INTERFACE)
target_compile_features(spectro_flags INTERFACE cxx_std_20)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(spectro_flags INTERFACE
        -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wno-sign-conversion
        # DSP inner loops never inspect errno; this lets the compiler vectorise them.
        -fno-math-errno)
    if(SPECTRO_WARNINGS_AS_ERRORS)
        target_compile_options(spectro_flags INTERFACE -Werror)
    endif()
    if(SPECTRO_NATIVE_ARCH)
        include(CheckCXXCompilerFlag)
        check_cxx_compiler_flag(-march=native SPECTRO_HAVE_MARCH_NATIVE)
        if(SPECTRO_HAVE_MARCH_NATIVE)
            target_compile_options(spectro_flags INTERFACE -march=native)
        endif()
    endif()
elseif(MSVC)
    target_compile_options(spectro_flags INTERFACE
        /W4
        /wd4324)  # "structure was padded due to alignment specifier": alignas(64) is on purpose
    target_compile_definitions(spectro_flags INTERFACE
        NOMINMAX WIN32_LEAN_AND_MEAN
        # fopen(), getenv(), strerror() ... are used as the C++ standard has them.
        _CRT_SECURE_NO_WARNINGS)
    if(SPECTRO_WARNINGS_AS_ERRORS)
        target_compile_options(spectro_flags INTERFACE /WX)
    endif()
    if(SPECTRO_NATIVE_ARCH AND CMAKE_CXX_COMPILER_ARCHITECTURE_ID STREQUAL "x64" AND NOT CMAKE_CROSSCOMPILING)
        # MSVC has no -march=native: use AVX2 if this CPU and Windows support it
        # (with the FMA and BMI instructions that /arch:AVX2 also uses).
        try_run(SPECTRO_AVX2_RUNS SPECTRO_AVX2_COMPILES
            SOURCE_FROM_CONTENT avx2_check.cpp [[
#include <intrin.h>
int main()
{
    int r[4];
    __cpuid(r, 0);
    if (r[0] < 7)
        return 1;
    __cpuid(r, 1);
    const bool fma = (r[2] >> 12) & 1, osxsave = (r[2] >> 27) & 1, avx = (r[2] >> 28) & 1;
    if (!fma || !osxsave || !avx || (_xgetbv(0) & 6) != 6)  // the OS saves the YMM registers
        return 1;
    __cpuidex(r, 7, 0);
    const bool bmi1 = (r[1] >> 3) & 1, avx2 = (r[1] >> 5) & 1, bmi2 = (r[1] >> 8) & 1;
    return bmi1 && avx2 && bmi2 ? 0 : 1;
}
]])
        if(SPECTRO_AVX2_COMPILES AND SPECTRO_AVX2_RUNS EQUAL 0)
            target_compile_options(spectro_flags INTERFACE /arch:AVX2)
            message(STATUS "Native CPU: AVX2 (/arch:AVX2)")
        endif()
    endif()
endif()

# ---------------------------------------------------------------------------
# Core library: radio sources, DSP and the pipeline that connects them.
# No graphics dependencies.
# ---------------------------------------------------------------------------
add_library(spectro_core STATIC
    src/util/log.cpp
    src/util/units.cpp
    src/util/json.cpp
    src/util/thread_util.cpp
    src/gfx/vk_portability.cpp
    src/dsp/window.cpp
    src/dsp/spectrum_engine.cpp
    src/dsp/fm_demod.cpp
    src/dsp/signal_classifier.cpp
    src/dsp/fsk4_front.cpp
    src/dsp/dmr_coding.cpp
    src/dsp/dmr_decoder.cpp
    src/dsp/dmr_transmitter.cpp
    src/dsp/p25_coding.cpp
    src/dsp/p25_decoder.cpp
    src/dsp/p25_transmitter.cpp
    src/dsp/p25_trunking.cpp
    src/dsp/p25_phase2_coding.cpp
    src/dsp/p25_phase2_decoder.cpp
    src/dsp/p25_phase2_transmitter.cpp
    src/dsp/ambe_vocoder.cpp
    src/radio/iq_source.cpp
    src/radio/sim_source.cpp
    src/radio/file_source.cpp
    src/radio/acquisition.cpp
    src/audio/listener.cpp
    src/audio/scanner.cpp
    src/audio/voice_playout.cpp
    src/audio/heard_channels.cpp
    src/audio/trunk_follower.cpp
    src/audio/control_channels.cpp
    src/audio/tuning_schedule.cpp
    src/audio/voice_overs.cpp
    src/audio/transcriber.cpp
    src/app/options.cpp
    src/app/pipeline.cpp)
target_include_directories(spectro_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(spectro_core
    PUBLIC  spectro_flags Threads::Threads
    PRIVATE spectro_fftw)
if(SPECTRO_HAVE_BLADERF)
    target_sources(spectro_core PRIVATE src/radio/bladerf_source.cpp)
    target_link_libraries(spectro_core PRIVATE spectro_bladerf)
    target_compile_definitions(spectro_core PUBLIC SPECTRO_HAVE_BLADERF=1)
else()
    target_compile_definitions(spectro_core PUBLIC SPECTRO_HAVE_BLADERF=0)
endif()

if(SPECTRO_HAVE_MBELIB)
    target_link_libraries(spectro_core PRIVATE spectro_mbelib)
    target_compile_definitions(spectro_core PUBLIC SPECTRO_HAVE_MBELIB=1)
else()
    target_compile_definitions(spectro_core PUBLIC SPECTRO_HAVE_MBELIB=0)
endif()

if(SPECTRO_HAVE_WHISPER)
    target_link_libraries(spectro_core PRIVATE spectro_whisper)
    target_compile_definitions(spectro_core PUBLIC SPECTRO_HAVE_WHISPER=1)
else()
    target_compile_definitions(spectro_core PUBLIC SPECTRO_HAVE_WHISPER=0)
endif()

if(SPECTRO_HAVE_RTLSDR)
    target_sources(spectro_core PRIVATE src/radio/rtlsdr_source.cpp)
    target_link_libraries(spectro_core PRIVATE spectro_rtlsdr)
    target_compile_definitions(spectro_core PUBLIC SPECTRO_HAVE_RTLSDR=1)
else()
    target_compile_definitions(spectro_core PUBLIC SPECTRO_HAVE_RTLSDR=0)
endif()

# ---------------------------------------------------------------------------
# Application
# ---------------------------------------------------------------------------
add_executable(spectrogram
    src/main.cpp
    src/app/signals.cpp
    src/app/headless.cpp)
target_link_libraries(spectrogram PRIVATE spectro_core spectro_flags)
target_compile_definitions(spectrogram PRIVATE SPECTRO_VERSION="${PROJECT_VERSION}")
if(MSVC)
    # Windows: narrow strings (the command line, file names) are UTF-8, as on
    # Linux and macOS.
    target_sources(spectrogram PRIVATE src/app/spectrogram.manifest)
endif()

if(SPECTRO_BUILD_GUI)
    include(Shaders)
    target_sources(spectrogram PRIVATE
        src/app/app.cpp
        src/gfx/vk_context.cpp
        src/gfx/renderer.cpp
        src/gfx/colormap.cpp
        src/gfx/camera.cpp
        src/gfx/png_writer.cpp
        src/ui/ui.cpp
        src/ui/axes.cpp)
    target_link_libraries(spectrogram PRIVATE
        spectro_vulkan spectro_glfw spectro_imgui spectro_zlib)
    target_compile_definitions(spectrogram PRIVATE SPECTRO_HAVE_GUI=1 GLFW_INCLUDE_NONE)
    if(SPECTRO_HAVE_AUDIO)
        target_sources(spectrogram PRIVATE src/audio/audio_output.cpp)
        target_link_libraries(spectrogram PRIVATE spectro_miniaudio)
        target_compile_definitions(spectrogram PRIVATE SPECTRO_HAVE_AUDIO=1)
    else()
        target_compile_definitions(spectrogram PRIVATE SPECTRO_HAVE_AUDIO=0)
    endif()
    spectro_add_shaders(spectrogram
        INCLUDES shaders/common.glsl
        SOURCES
            shaders/surface.vert
            shaders/surface.frag
            shaders/line.vert
            shaders/line.frag)
else()
    target_compile_definitions(spectrogram PRIVATE SPECTRO_HAVE_GUI=0)
endif()

install(TARGETS spectrogram RUNTIME DESTINATION bin)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(SPECTRO_BUILD_TESTS)
    enable_testing()
    add_executable(spectro_tests
        tests/test_main.cpp
        tests/test_ring.cpp
        tests/test_units.cpp
        tests/test_spectrum.cpp
        tests/test_sources.cpp
        tests/test_audio.cpp
        tests/test_scanner.cpp
        tests/test_classifier.cpp
        tests/test_dmr.cpp
        tests/test_p25.cpp
        tests/test_p25_phase2.cpp
        tests/test_follow.cpp
        tests/test_control_channels.cpp
        tests/test_schedule.cpp
        tests/test_transcribe.cpp
        tests/test_platform.cpp)
    target_link_libraries(spectro_tests PRIVATE spectro_core spectro_flags)
    if(MSVC)
        target_sources(spectro_tests PRIVATE src/app/spectrogram.manifest)
    endif()
    if(SPECTRO_HAVE_WHISPER)
        # A recording of speech that comes with whisper.cpp, for a test that
        # transcribes it (with a model named by SPECTRO_WHISPER_MODEL).
        target_compile_definitions(spectro_tests PRIVATE
            SPECTRO_WHISPER_SAMPLE="${whisper_cpp_SOURCE_DIR}/samples/jfk.wav")
    endif()
    add_test(NAME spectro_tests COMMAND spectro_tests)
endif()
