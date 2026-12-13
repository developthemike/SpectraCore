# Locates every third-party dependency.
#
# Policy: use what is installed on the system when it is there, and otherwise
# download a pinned, checksummed release into the build tree (never into the
# system).  The result is always the same set of targets:
#
#   spectro_fftw        single-precision FFTW                  (required)
#   spectro_bladerf     libbladeRF                             (optional, system)
#   spectro_rtlsdr      librtlsdr                              (optional, system)
#   spectro_mbelib      mbelib-neo, the AMBE+2 vocoder         (optional, off by default, always fetched)
#   spectro_whisper     whisper.cpp, speech to text            (optional, off by default, always fetched)
#
# and, when SPECTRO_BUILD_GUI is ON:
#
#   spectro_vulkan      Vulkan headers + loader
#   spectro_glfw        GLFW 3.3+
#   spectro_imgui       Dear ImGui + its GLFW/Vulkan backends  (always fetched)
#   spectro_miniaudio   miniaudio, for audio output            (optional, always fetched)
#   spectro_zlib        zlib, for PNG screenshots              (required)
#
# plus SPECTRO_SHADER_COMPILER / SPECTRO_SHADER_COMPILER_KIND for Shaders.cmake.
#
# Windows has no system packages to speak of, so there FFTW, zlib, the Vulkan
# headers, GLFW and the GLSL compiler are normally all fetched and built, and
# Visual Studio is the only thing to install.

include(FetchContent)

# Pinned releases --------------------------------------------------------------
set(SPECTRO_VULKAN_HEADERS_URL
    "https://github.com/KhronosGroup/Vulkan-Headers/archive/refs/tags/vulkan-sdk-1.4.341.0.tar.gz")
set(SPECTRO_VULKAN_HEADERS_SHA256 d73bc5036b6556b741f6985ff600ca720308c5f2850e4a43ceb498bd3de069e7)

set(SPECTRO_GLFW_URL "https://github.com/glfw/glfw/archive/refs/tags/3.4.tar.gz")
set(SPECTRO_GLFW_SHA256 c038d34200234d071fae9345bc455e4a8f2f544ab60150765d7704e08f3dac01)

set(SPECTRO_IMGUI_URL "https://github.com/ocornut/imgui/archive/refs/tags/v1.93.0.tar.gz")
set(SPECTRO_IMGUI_SHA256 f7bf6bc76e5d79d40d751096663e6c5d18daf08129dd52e7f7b09e4251c8eeee)

set(SPECTRO_MINIAUDIO_URL "https://github.com/mackron/miniaudio/archive/refs/tags/0.11.26.tar.gz")
set(SPECTRO_MINIAUDIO_SHA256 838ba55a21c9142adf7b76bdc4351e5cd8b7ae128f46b25ec25f94ae9969c600)

# The release's source archive, not GitHub's archive of the tag: it carries
# the PFFFT sources mbelib-neo builds with (third_party/), which it would
# otherwise download from a GitHub repository that no longer exists.
set(SPECTRO_MBELIB_URL
    "https://github.com/arancormonk/mbelib-neo/releases/download/v2.6.11/mbelib-neo-2.6.11-source.tar.gz")
set(SPECTRO_MBELIB_SHA256 2732737e0cfb8984856dd0fed41c2670f739e95ee78a467a6cc01045a86c2960)

set(SPECTRO_WHISPER_URL "https://github.com/ggml-org/whisper.cpp/archive/refs/tags/v1.9.5.tar.gz")
set(SPECTRO_WHISPER_SHA256 ff1a9053feb509ff9d7729703355541ae9690073a6b1c40eb692c962e0dc1720)

set(SPECTRO_GLSLANG_URL
    "https://github.com/KhronosGroup/glslang/archive/refs/tags/vulkan-sdk-1.4.341.0.tar.gz")
set(SPECTRO_GLSLANG_SHA256 18cdf7d40a39001dde842c6a1338b2c9321ac5e487139b9d52b4b9c666da3c86)

# FFTW's own release tarball: the git repository lacks the generated codelets.
set(SPECTRO_FFTW_URL "https://www.fftw.org/fftw-3.3.11.tar.gz")
set(SPECTRO_FFTW_SHA256 5630c24cdeb33b131612f7eb4b1a9934234754f9f388ff8617458d0be6f239a1)

set(SPECTRO_ZLIB_URL "https://github.com/madler/zlib/releases/download/v1.4/zlib-1.4.tar.gz")
set(SPECTRO_ZLIB_SHA256 02dd159783677a749c04adbdd02b55b8a2bcc7e054f51b76b549199a916ad584)

# A short platform name for install hints in messages: "apt", "brew" or "windows".
if(WIN32)
    set(SPECTRO_HINT_PLATFORM windows)
elseif(APPLE)
    set(SPECTRO_HINT_PLATFORM brew)
else()
    set(SPECTRO_HINT_PLATFORM apt)
endif()

# The target's processor family, for choosing SIMD flags.  MSVC reports the
# architecture it compiles for; CMAKE_SYSTEM_PROCESSOR is the host's there.
if(MSVC)
    set(_spectro_arch "${CMAKE_C_COMPILER_ARCHITECTURE_ID}")
else()
    set(_spectro_arch "${CMAKE_SYSTEM_PROCESSOR}")
endif()
if(_spectro_arch MATCHES "^(x64|X86|x86|x86_64|AMD64|amd64|i[3-6]86)$")
    set(SPECTRO_TARGET_X86 TRUE)
else()
    set(SPECTRO_TARGET_X86 FALSE)
endif()

# Downloads and unpacks <name> without running its own CMakeLists.txt.
# Sets <name>_SOURCE_DIR in the caller's scope.
macro(spectro_fetch_sources name url sha256)
    if(NOT SPECTRO_FETCH_MISSING)
        message(FATAL_ERROR
            "${name} is not installed and SPECTRO_FETCH_MISSING is OFF.\n"
            "Install it system-wide or configure with -DSPECTRO_FETCH_MISSING=ON.")
    endif()
    FetchContent_Declare(${name}
        URL "${url}"
        URL_HASH SHA256=${sha256}
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        # A sub-directory that does not exist: FetchContent then only downloads.
        SOURCE_SUBDIR spectro-sources-only)
    FetchContent_MakeAvailable(${name})
endmacro()

find_package(Threads REQUIRED)
# pkg-config is how Linux and Homebrew describe their libraries.  It is not
# used with MSVC: a pkg-config found on such a system (Strawberry Perl, MSYS2)
# describes libraries built for another compiler.
if(NOT MSVC)
    find_package(PkgConfig QUIET)
endif()

# --- FFTW ----------------------------------------------------------------------
# Builds single-precision FFTW from its release with its own CMake project, as
# a static library.  A function, so that the settings below stay local to it.
function(spectro_build_fftw)
    set(BUILD_SHARED_LIBS OFF)
    set(BUILD_TESTS       OFF)
    set(ENABLE_FLOAT      ON)
    set(ENABLE_THREADS    OFF)
    set(ENABLE_OPENMP     OFF)
    set(DISABLE_FORTRAN   ON)
    if(SPECTRO_TARGET_X86)
        # SIMD codelets, each compiled for its own instruction set and chosen at
        # run time by what the CPU supports.
        set(ENABLE_SSE2 ON)
        set(ENABLE_AVX  ON)
        if(MSVC)
            # FFTW's CMake project replaces the AVX2 flags with -mfma for GCC and
            # Clang, which then cannot compile them; MSVC has no such flag.
            set(ENABLE_AVX2 ON)
        endif()
    endif()
    set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)  # let the settings above override its option()s
    # It asks for CMake 3.0, which CMake 4 no longer emulates.
    set(CMAKE_POLICY_VERSION_MINIMUM 3.10)
    set(CMAKE_WARN_DEPRECATED OFF)
    FetchContent_Declare(fftw
        URL "${SPECTRO_FFTW_URL}"
        URL_HASH SHA256=${SPECTRO_FFTW_SHA256}
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        EXCLUDE_FROM_ALL SYSTEM)
    FetchContent_MakeAvailable(fftw)
    # Its target only names its include directory for an installed copy.
    target_include_directories(spectro_fftw SYSTEM INTERFACE "${fftw_SOURCE_DIR}/api")
    target_link_libraries(spectro_fftw INTERFACE fftw3f)
endfunction()

add_library(spectro_fftw INTERFACE)
set(SPECTRO_HAVE_FFTW OFF)
if(PKG_CONFIG_FOUND)
    pkg_check_modules(FFTW3F QUIET IMPORTED_TARGET fftw3f)
    if(FFTW3F_FOUND)
        target_link_libraries(spectro_fftw INTERFACE PkgConfig::FFTW3F)
        set(SPECTRO_HAVE_FFTW ON)
        message(STATUS "FFTW: system package (${FFTW3F_VERSION})")
    endif()
endif()
if(NOT SPECTRO_HAVE_FFTW)
    # A CMake package, such as vcpkg's or one installed by FFTW's own CMake build.
    find_package(FFTW3f CONFIG QUIET)
    if(TARGET FFTW3::fftw3f)
        target_link_libraries(spectro_fftw INTERFACE FFTW3::fftw3f)
        set(SPECTRO_HAVE_FFTW ON)
        message(STATUS "FFTW: CMake package (${FFTW3f_DIR})")
    endif()
endif()
if(NOT SPECTRO_HAVE_FFTW)
    find_path(FFTW3F_INCLUDE_DIR fftw3.h)
    find_library(FFTW3F_LIBRARY NAMES fftw3f libfftw3f-3 fftw3f-3)
    if(FFTW3F_INCLUDE_DIR AND FFTW3F_LIBRARY)
        target_include_directories(spectro_fftw INTERFACE "${FFTW3F_INCLUDE_DIR}")
        target_link_libraries(spectro_fftw INTERFACE "${FFTW3F_LIBRARY}")
        set(SPECTRO_HAVE_FFTW ON)
        message(STATUS "FFTW: ${FFTW3F_LIBRARY}")
    endif()
endif()
if(NOT SPECTRO_HAVE_FFTW)
    if(NOT SPECTRO_FETCH_MISSING)
        if(SPECTRO_HINT_PLATFORM STREQUAL "brew")
            set(_fftw_how "brew install fftw")
        elseif(SPECTRO_HINT_PLATFORM STREQUAL "windows")
            set(_fftw_how "vcpkg install fftw3 (and use the vcpkg toolchain file)")
        else()
            set(_fftw_how "sudo apt install libfftw3-dev")
        endif()
        message(FATAL_ERROR
            "FFTW (single precision) is not installed and SPECTRO_FETCH_MISSING is OFF.\n"
            "Install it, e.g. with: ${_fftw_how}\n"
            "or configure with -DSPECTRO_FETCH_MISSING=ON.")
    endif()
    spectro_build_fftw()
    message(STATUS "FFTW: building from source")
endif()

# --- libbladeRF (optional) -------------------------------------------------------
set(SPECTRO_HAVE_BLADERF OFF)
if(SPECTRO_WITH_BLADERF)
    if(PKG_CONFIG_FOUND)
        pkg_check_modules(BLADERF IMPORTED_TARGET libbladeRF)
    endif()
    if(BLADERF_FOUND)
        add_library(spectro_bladerf INTERFACE)
        target_link_libraries(spectro_bladerf INTERFACE PkgConfig::BLADERF)
        set(SPECTRO_HAVE_BLADERF ON)
    else()
        find_path(BLADERF_INCLUDE_DIR libbladeRF.h)
        find_library(BLADERF_LIBRARY NAMES bladeRF)
        if(BLADERF_INCLUDE_DIR AND BLADERF_LIBRARY)
            add_library(spectro_bladerf INTERFACE)
            target_include_directories(spectro_bladerf SYSTEM INTERFACE "${BLADERF_INCLUDE_DIR}")
            target_link_libraries(spectro_bladerf INTERFACE "${BLADERF_LIBRARY}")
            set(SPECTRO_HAVE_BLADERF ON)
        endif()
    endif()
    if(SPECTRO_HAVE_BLADERF)
        message(STATUS "libbladeRF: found")
    else()
        if(SPECTRO_HINT_PLATFORM STREQUAL "brew")
            set(_bladerf_how "Install it with e.g. 'brew install libbladerf'.")
        elseif(SPECTRO_HINT_PLATFORM STREQUAL "windows")
            set(_bladerf_how "To add it, point CMAKE_PREFIX_PATH at a libbladeRF with its header "
                             "and import library (see the README).")
        else()
            set(_bladerf_how "Install it with e.g. 'sudo apt install libbladerf-dev'.")
        endif()
        string(CONCAT _bladerf_how ${_bladerf_how})
        message(WARNING
            "libbladeRF was not found: building WITHOUT radio support "
            "(only the simulator and file playback will work). ${_bladerf_how}")
    endif()
else()
    message(STATUS "libbladeRF: disabled (SPECTRO_WITH_BLADERF=OFF)")
endif()

# --- librtlsdr (optional) --------------------------------------------------------
set(SPECTRO_HAVE_RTLSDR OFF)
if(SPECTRO_WITH_RTLSDR)
    if(PKG_CONFIG_FOUND)
        pkg_check_modules(RTLSDR IMPORTED_TARGET librtlsdr)
    endif()
    if(RTLSDR_FOUND)
        add_library(spectro_rtlsdr INTERFACE)
        target_link_libraries(spectro_rtlsdr INTERFACE PkgConfig::RTLSDR)
        set(SPECTRO_HAVE_RTLSDR ON)
    else()
        find_path(RTLSDR_INCLUDE_DIR rtl-sdr.h)
        find_library(RTLSDR_LIBRARY NAMES rtlsdr)
        if(RTLSDR_INCLUDE_DIR AND RTLSDR_LIBRARY)
            add_library(spectro_rtlsdr INTERFACE)
            target_include_directories(spectro_rtlsdr SYSTEM INTERFACE "${RTLSDR_INCLUDE_DIR}")
            target_link_libraries(spectro_rtlsdr INTERFACE "${RTLSDR_LIBRARY}")
            set(SPECTRO_HAVE_RTLSDR ON)
        endif()
    endif()
    if(SPECTRO_HAVE_RTLSDR)
        message(STATUS "librtlsdr: found")
    else()
        if(SPECTRO_HINT_PLATFORM STREQUAL "brew")
            set(_rtlsdr_how "install it with e.g. 'brew install librtlsdr'")
        elseif(SPECTRO_HINT_PLATFORM STREQUAL "windows")
            # vcpkg's toolchain file is the usual way in, and is easy to get wrong.
            if(VCPKG_TOOLCHAIN)
                # Often Visual Studio's own vcpkg: its developer shells set VCPKG_ROOT to it.
                set(_rtlsdr_how "it is not in ${VCPKG_INSTALLED_DIR}/${VCPKG_TARGET_TRIPLET}: use the "
                                "toolchain file of the vcpkg that 'vcpkg install rtlsdr' ran in, not "
                                "Visual Studio's own vcpkg, which is the VCPKG_ROOT of its developer shells")
            elseif(CMAKE_TOOLCHAIN_FILE MATCHES "vcpkg\\.cmake$")
                set(_rtlsdr_how "CMake reads a toolchain file only when a build folder is first "
                                "configured: use it with a new build folder")
            else()
                set(_rtlsdr_how "install it with 'vcpkg install rtlsdr', then configure a new build "
                                "folder with -DCMAKE_TOOLCHAIN_FILE=<that vcpkg>/scripts/buildsystems/vcpkg.cmake")
            endif()
            string(CONCAT _rtlsdr_how ${_rtlsdr_how})
        else()
            set(_rtlsdr_how "install it with e.g. 'sudo apt install librtlsdr-dev'")
        endif()
        message(STATUS
            "librtlsdr: not found, building without RTL-SDR support (${_rtlsdr_how})")
    endif()
else()
    message(STATUS "librtlsdr: disabled (SPECTRO_WITH_RTLSDR=OFF)")
endif()

# --- mbelib-neo (optional) -------------------------------------------------------
# Decodes the AMBE+2 voice of DMR.  Off by default: the library is GPL-2.0-or-
# later and the codec is patented (see the README).  It is built from its own
# CMake project, which fetches the PFFFT revision it pins; only the static
# library is built, and only what is called from it ends up in the program.
set(SPECTRO_HAVE_MBELIB OFF)
if(SPECTRO_WITH_MBELIB)
    if(NOT SPECTRO_FETCH_MISSING)
        message(FATAL_ERROR "SPECTRO_WITH_MBELIB needs SPECTRO_FETCH_MISSING=ON: mbelib-neo is always fetched.")
    endif()
    set(MBELIB_BUILD_TESTS        OFF CACHE BOOL "" FORCE)
    set(MBELIB_BUILD_EXAMPLES     OFF CACHE BOOL "" FORCE)
    set(MBELIB_BUILD_DOCS         OFF CACHE BOOL "" FORCE)
    set(MBELIB_WARNINGS_AS_ERRORS OFF CACHE BOOL "" FORCE)
    set(MBELIB_ENABLE_NATIVE      ${SPECTRO_NATIVE_ARCH} CACHE BOOL "" FORCE)
    FetchContent_Declare(mbelib_neo
        URL "${SPECTRO_MBELIB_URL}"
        URL_HASH SHA256=${SPECTRO_MBELIB_SHA256}
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        EXCLUDE_FROM_ALL)
    FetchContent_MakeAvailable(mbelib_neo)
    add_library(spectro_mbelib INTERFACE)
    target_link_libraries(spectro_mbelib INTERFACE mbe_neo::mbe_static)
    set(SPECTRO_HAVE_MBELIB ON)
    message(STATUS "DMR voice: mbelib-neo (fetched)")
else()
    message(STATUS "DMR voice: not decoded (SPECTRO_WITH_MBELIB=OFF)")
endif()

# --- whisper.cpp (optional) ------------------------------------------------------
# Speech to text for the decoded voice.  MIT licensed, as are the Whisper
# models it reads (downloaded separately: see the README).  Its CMake project
# is built as a static library, without its examples or tests; only what is
# linked from it is built.  It runs on the CPU on Linux and Windows, or with
# SPECTRO_WHISPER_CUDA on an NVIDIA GPU (ggml's CUDA back end, which needs the
# CUDA Toolkit), or with SPECTRO_WHISPER_VULKAN on any GPU with a Vulkan
# driver (ggml's Vulkan back end, which needs glslc to build its shaders); on
# macOS ggml's defaults put it on the GPU through Metal.
set(SPECTRO_HAVE_WHISPER OFF)
if(SPECTRO_WITH_WHISPER)
    if(NOT SPECTRO_FETCH_MISSING)
        message(FATAL_ERROR "SPECTRO_WITH_WHISPER needs SPECTRO_FETCH_MISSING=ON: whisper.cpp is always fetched.")
    endif()
    if(SPECTRO_WHISPER_CUDA)
        if(APPLE)
            message(FATAL_ERROR "SPECTRO_WHISPER_CUDA is for NVIDIA GPUs on Linux and Windows: "
                                "on macOS whisper.cpp runs on the GPU already, through Metal.")
        endif()
        # ggml looks for it too, but only says "CUDA Toolkit not found".
        find_package(CUDAToolkit QUIET)
        if(NOT CUDAToolkit_FOUND)
            message(FATAL_ERROR "SPECTRO_WHISPER_CUDA needs NVIDIA's CUDA Toolkit, which was not found: install it "
                                "(nvcc on the PATH), or point CUDAToolkit_ROOT at it, or turn SPECTRO_WHISPER_CUDA off.")
        endif()
    endif()
    if(SPECTRO_WHISPER_VULKAN)
        if(APPLE)
            message(FATAL_ERROR "SPECTRO_WHISPER_VULKAN is for Linux and Windows: "
                                "on macOS whisper.cpp runs on the GPU already, through Metal.")
        endif()
        if(SPECTRO_WHISPER_CUDA)
            message(FATAL_ERROR "SPECTRO_WHISPER_CUDA and SPECTRO_WHISPER_VULKAN are both on: Whisper runs on one GPU, "
                                "so turn one of them off.")
        endif()
        # ggml looks for them too, but only says what is missing, not where to
        # get it.  Like ggml, look in the Vulkan SDK for the SPIR-V headers.
        find_package(Vulkan QUIET COMPONENTS glslc)
        find_package(SPIRV-Headers CONFIG QUIET HINTS "$ENV{VULKAN_SDK}")
        if(NOT Vulkan_FOUND OR NOT SPIRV-Headers_FOUND)
            if(SPECTRO_HINT_PLATFORM STREQUAL "windows")
                set(_vulkan_hint "the Vulkan SDK from https://vulkan.lunarg.com")
            else()
                set(_vulkan_hint "'sudo apt install libvulkan-dev glslc spirv-headers' (Fedora: vulkan-loader-devel glslc spirv-headers-devel, Arch: vulkan-icd-loader vulkan-headers shaderc spirv-headers)")
            endif()
            message(FATAL_ERROR "SPECTRO_WHISPER_VULKAN needs the Vulkan headers and loader, and to build ggml's "
                                "shaders glslc (shaderc's GLSL compiler) and the SPIR-V headers; not all of them "
                                "were found. Install ${_vulkan_hint}, or point Vulkan_GLSLC_EXECUTABLE at glslc and "
                                "SPIRV-Headers_DIR at the headers' CMake files, or turn SPECTRO_WHISPER_VULKAN off.")
        endif()
    endif()
    set(WHISPER_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
    set(WHISPER_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(WHISPER_BUILD_SERVER   OFF CACHE BOOL "" FORCE)
    set(WHISPER_ALL_WARNINGS   OFF CACHE BOOL "" FORCE)
    set(GGML_ALL_WARNINGS      OFF CACHE BOOL "" FORCE)
    set(GGML_BUILD_TESTS       OFF CACHE BOOL "" FORCE)
    set(GGML_BUILD_EXAMPLES    OFF CACHE BOOL "" FORCE)
    set(GGML_CCACHE            OFF CACHE BOOL "" FORCE)
    set(GGML_OPENMP            OFF CACHE BOOL "" FORCE)  # its own thread pool will do
    set(GGML_NATIVE            ${SPECTRO_NATIVE_ARCH} CACHE BOOL "" FORCE)
    # Set either way, so that turning SPECTRO_WHISPER_CUDA or _VULKAN off
    # turns the back end off.
    # GGML_NATIVE also compiles the CUDA kernels for the build machine's GPU
    # only; without it they are built for a range of GPU generations, which
    # takes longer (CMAKE_CUDA_ARCHITECTURES, if set, chooses instead).
    set(GGML_CUDA              ${SPECTRO_WHISPER_CUDA} CACHE BOOL "" FORCE)
    set(GGML_VULKAN            ${SPECTRO_WHISPER_VULKAN} CACHE BOOL "" FORCE)
    if(APPLE)
        # Keep the Metal shader library embedded so the binary stays self-contained.
        set(GGML_METAL_EMBED_LIBRARY ON CACHE BOOL "" FORCE)
    endif()
    # Static, whatever the rest of the build does: whisper.cpp's project would
    # build shared libraries, and older CMake policies would let it.
    set(_spectro_shared_libs ${BUILD_SHARED_LIBS})
    set(BUILD_SHARED_LIBS OFF)
    set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
    FetchContent_Declare(whisper_cpp
        URL "${SPECTRO_WHISPER_URL}"
        URL_HASH SHA256=${SPECTRO_WHISPER_SHA256}
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        EXCLUDE_FROM_ALL SYSTEM)
    FetchContent_MakeAvailable(whisper_cpp)
    set(BUILD_SHARED_LIBS ${_spectro_shared_libs})
    unset(CMAKE_POLICY_DEFAULT_CMP0077)
    if(SPECTRO_WHISPER_VULKAN)
        # ggml finds the SPIR-V headers but does not use the target, so it
        # builds only with them on the compiler's own include path.
        target_link_libraries(ggml-vulkan PRIVATE SPIRV-Headers::SPIRV-Headers)
    endif()
    add_library(spectro_whisper INTERFACE)
    target_link_libraries(spectro_whisper INTERFACE whisper)
    set(SPECTRO_HAVE_WHISPER ON)
    if(SPECTRO_WHISPER_CUDA)
        message(STATUS "Speech to text: whisper.cpp (fetched), on NVIDIA GPUs with CUDA ${CUDAToolkit_VERSION}")
    elseif(SPECTRO_WHISPER_VULKAN)
        message(STATUS "Speech to text: whisper.cpp (fetched), on GPUs through Vulkan (glslc: ${Vulkan_GLSLC_EXECUTABLE})")
    else()
        message(STATUS "Speech to text: whisper.cpp (fetched)")
    endif()
else()
    if(SPECTRO_WHISPER_CUDA)
        message(WARNING "SPECTRO_WHISPER_CUDA does nothing without SPECTRO_WITH_WHISPER=ON.")
    endif()
    if(SPECTRO_WHISPER_VULKAN)
        message(WARNING "SPECTRO_WHISPER_VULKAN does nothing without SPECTRO_WITH_WHISPER=ON.")
    endif()
    message(STATUS "Speech to text: none (SPECTRO_WITH_WHISPER=OFF)")
endif()

# Everything below is only needed for the user interface.
if(NOT SPECTRO_BUILD_GUI)
    return()
endif()

# --- zlib ----------------------------------------------------------------------
add_library(spectro_zlib INTERFACE)
find_package(ZLIB QUIET)
if(ZLIB_FOUND)
    target_link_libraries(spectro_zlib INTERFACE ZLIB::ZLIB)
    message(STATUS "zlib: system (${ZLIB_VERSION_STRING})")
else()
    if(NOT SPECTRO_FETCH_MISSING)
        message(FATAL_ERROR "zlib is not installed and SPECTRO_FETCH_MISSING is OFF.")
    endif()
    # Like ImGui, compiled in from its sources (without the gz* file functions,
    # which are not needed for writing PNG files).
    spectro_fetch_sources(zlib_sources "${SPECTRO_ZLIB_URL}" ${SPECTRO_ZLIB_SHA256})
    set(_zlib_files adler32 compress crc32 deflate infback inffast inflate inftrees trees uncompr zutil)
    list(TRANSFORM _zlib_files PREPEND "${zlib_sources_SOURCE_DIR}/")
    list(TRANSFORM _zlib_files APPEND ".c")
    add_library(spectro_zlib_static STATIC ${_zlib_files})
    target_include_directories(spectro_zlib_static SYSTEM PUBLIC "${zlib_sources_SOURCE_DIR}")
    if(MSVC)
        target_compile_definitions(spectro_zlib_static PRIVATE _CRT_SECURE_NO_DEPRECATE _CRT_NONSTDC_NO_DEPRECATE)
    endif()
    target_link_libraries(spectro_zlib INTERFACE spectro_zlib_static)
    message(STATUS "zlib: fetched")
endif()

# --- Vulkan --------------------------------------------------------------------
# Windows without the Vulkan SDK: the loader, vulkan-1.dll, comes with every GPU
# driver, but its import library only with the SDK.  An import library holds no
# more than the names the DLL exports, so this makes one from every function
# the headers in <include_dir> declare (the program only imports those it
# calls), and returns its path in <out_var>.
function(spectro_make_vulkan_import_library include_dir out_var)
    if(CMAKE_C_COMPILER_ARCHITECTURE_ID STREQUAL "x64")
        set(machine x64)
    elseif(CMAKE_C_COMPILER_ARCHITECTURE_ID STREQUAL "ARM64")
        set(machine arm64)
    else()
        # (32-bit x86 would need the decorated names of __stdcall functions.)
        message(FATAL_ERROR
            "The Vulkan loader's import library (vulkan-1.lib) was not found. "
            "Install the Vulkan SDK: https://vulkan.lunarg.com/sdk/home#windows")
    endif()
    set(names "")
    foreach(header vulkan_core.h vulkan_win32.h)
        file(STRINGS "${include_dir}/vulkan/${header}" prototypes
             REGEX "^VKAPI_ATTR .* VKAPI_CALL vk[A-Za-z0-9_]+\\(")
        foreach(prototype IN LISTS prototypes)
            string(REGEX REPLACE "^.* VKAPI_CALL (vk[A-Za-z0-9_]+)\\(.*$" "\\1" name "${prototype}")
            list(APPEND names "${name}")
        endforeach()
    endforeach()
    list(REMOVE_DUPLICATES names)
    list(JOIN names "\n    " exports)
    set(dir "${CMAKE_BINARY_DIR}/vulkan-loader")
    file(CONFIGURE OUTPUT "${dir}/vulkan-1.def"
         CONTENT "LIBRARY vulkan-1.dll\nEXPORTS\n    ${exports}\n" @ONLY)  # rewritten only if changed
    set(lib "${dir}/vulkan-1.lib")
    if(NOT EXISTS "${lib}" OR "${dir}/vulkan-1.def" IS_NEWER_THAN "${lib}")
        execute_process(
            COMMAND "${CMAKE_AR}" /nologo "/def:${dir}/vulkan-1.def" "/machine:${machine}" "/out:${lib}"
            RESULT_VARIABLE result
            OUTPUT_VARIABLE output
            ERROR_VARIABLE  output)
        if(NOT result EQUAL 0)
            message(FATAL_ERROR "Could not make an import library for vulkan-1.dll:\n${output}")
        endif()
    endif()
    set(${out_var} "${lib}" PARENT_SCOPE)
endfunction()

add_library(spectro_vulkan INTERFACE)
find_package(Vulkan QUIET)
if(Vulkan_FOUND)
    target_link_libraries(spectro_vulkan INTERFACE Vulkan::Vulkan)
    message(STATUS "Vulkan: system SDK/dev package (${Vulkan_VERSION})")
else()
    # No development package.  The loader itself ships with every GPU driver
    # (or via Homebrew / the Vulkan SDK on macOS), so link against the runtime
    # library and bring our own headers.
    find_library(SPECTRO_VULKAN_LOADER
        NAMES vulkan libvulkan.so.1 vulkan-1
        HINTS ENV VULKAN_SDK
        PATH_SUFFIXES lib)
    if(NOT SPECTRO_VULKAN_LOADER AND NOT MSVC)
        if(SPECTRO_HINT_PLATFORM STREQUAL "brew")
            set(_vulkan_hint "brew install vulkan-loader molten-vk")
        elseif(SPECTRO_HINT_PLATFORM STREQUAL "windows")
            set(_vulkan_hint "the Vulkan SDK from https://vulkan.lunarg.com")
        else()
            set(_vulkan_hint "sudo apt install libvulkan1 mesa-vulkan-drivers")
        endif()
        message(FATAL_ERROR
            "The Vulkan loader (libvulkan) was not found. Install a Vulkan loader/driver, "
            "e.g. '${_vulkan_hint}'.")
    endif()
    find_path(SPECTRO_VULKAN_INCLUDE_DIR
        NAMES vulkan/vulkan.h
        HINTS ENV VULKAN_SDK
        PATH_SUFFIXES include)
    if(NOT SPECTRO_VULKAN_INCLUDE_DIR)
        spectro_fetch_sources(vulkan_headers
            "${SPECTRO_VULKAN_HEADERS_URL}" ${SPECTRO_VULKAN_HEADERS_SHA256})
        set(SPECTRO_VULKAN_INCLUDE_DIR "${vulkan_headers_SOURCE_DIR}/include")
        set(_vulkan_headers "fetched headers")
    else()
        set(_vulkan_headers "system headers")
    endif()
    if(SPECTRO_VULKAN_LOADER)
        set(_vulkan_loader "${SPECTRO_VULKAN_LOADER}")
        message(STATUS "Vulkan: ${_vulkan_headers} + system loader ${_vulkan_loader}")
    else()
        spectro_make_vulkan_import_library("${SPECTRO_VULKAN_INCLUDE_DIR}" _vulkan_loader)
        message(STATUS "Vulkan: ${_vulkan_headers} + the GPU driver's vulkan-1.dll (import library made from the headers)")
    endif()
    target_include_directories(spectro_vulkan SYSTEM INTERFACE "${SPECTRO_VULKAN_INCLUDE_DIR}")
    target_link_libraries(spectro_vulkan INTERFACE "${_vulkan_loader}")
endif()
if(MSVC)
    # Load vulkan-1.dll when Vulkan is first used, not when the program starts:
    # then it starts (--headless, --help) on a system without a Vulkan driver.
    # It asks glfwVulkanSupported() before any Vulkan call.
    target_link_options(spectro_vulkan INTERFACE "/DELAYLOAD:vulkan-1.dll")
    target_link_libraries(spectro_vulkan INTERFACE delayimp)
endif()

# --- GLFW ----------------------------------------------------------------------
add_library(spectro_glfw INTERFACE)
find_package(glfw3 3.3 CONFIG QUIET)
if(TARGET glfw)
    target_link_libraries(spectro_glfw INTERFACE glfw)
    message(STATUS "GLFW: system dev package (${glfw3_VERSION})")
else()
    # Is the GLFW shared library installed without its headers?  Then fetching
    # the headers alone is enough.  They are GLFW 3.4 headers, so the installed
    # library must be at least that version (its real file name carries it).
    find_library(SPECTRO_GLFW_RUNTIME NAMES glfw glfw3 libglfw.so.3)
    set(SPECTRO_GLFW_RUNTIME_USABLE FALSE)
    if(SPECTRO_GLFW_RUNTIME)
        get_filename_component(_glfw_real "${SPECTRO_GLFW_RUNTIME}" REALPATH)
        if(_glfw_real MATCHES "\\.so\\.([0-9]+)\\.([0-9]+)" OR
           _glfw_real MATCHES "\\.([0-9]+)\\.([0-9]+)\\.dylib$")
            # (Nested on purpose: CMAKE_MATCH_n is only set once MATCHES has run.)
            if("${CMAKE_MATCH_1}.${CMAKE_MATCH_2}" VERSION_GREATER_EQUAL "3.4")
                set(SPECTRO_GLFW_RUNTIME_USABLE TRUE)
            endif()
        endif()
    endif()
    if(SPECTRO_GLFW_RUNTIME_USABLE)
        spectro_fetch_sources(glfw_headers "${SPECTRO_GLFW_URL}" ${SPECTRO_GLFW_SHA256})
        target_include_directories(spectro_glfw SYSTEM INTERFACE
            "${glfw_headers_SOURCE_DIR}/include")
        target_link_libraries(spectro_glfw INTERFACE "${SPECTRO_GLFW_RUNTIME}")
        message(STATUS "GLFW: fetched headers + system runtime ${SPECTRO_GLFW_RUNTIME}")
    else()
        if(NOT SPECTRO_FETCH_MISSING)
            if(SPECTRO_HINT_PLATFORM STREQUAL "brew")
                message(FATAL_ERROR "GLFW is not installed (try 'brew install glfw').")
            elseif(SPECTRO_HINT_PLATFORM STREQUAL "windows")
                message(FATAL_ERROR "GLFW is not installed (try 'vcpkg install glfw3' with the vcpkg toolchain file).")
            else()
                message(FATAL_ERROR "GLFW is not installed (try 'sudo apt install libglfw3-dev').")
            endif()
        endif()
        # Build GLFW from source.  On Linux this needs the X11 and/or Wayland
        # development headers; GLFW's own configure step reports what is missing.
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
        set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)
        FetchContent_Declare(glfw
            URL "${SPECTRO_GLFW_URL}"
            URL_HASH SHA256=${SPECTRO_GLFW_SHA256}
            DOWNLOAD_EXTRACT_TIMESTAMP TRUE
            EXCLUDE_FROM_ALL SYSTEM)
        FetchContent_MakeAvailable(glfw)
        target_link_libraries(spectro_glfw INTERFACE glfw)
        message(STATUS "GLFW: building from source")
    endif()
endif()

# --- Dear ImGui ----------------------------------------------------------------
# ImGui is distributed as sources meant to be compiled into the application.
spectro_fetch_sources(imgui "${SPECTRO_IMGUI_URL}" ${SPECTRO_IMGUI_SHA256})
add_library(spectro_imgui STATIC
    "${imgui_SOURCE_DIR}/imgui.cpp"
    "${imgui_SOURCE_DIR}/imgui_draw.cpp"
    "${imgui_SOURCE_DIR}/imgui_tables.cpp"
    "${imgui_SOURCE_DIR}/imgui_widgets.cpp"
    "${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp"
    "${imgui_SOURCE_DIR}/backends/imgui_impl_vulkan.cpp")
target_include_directories(spectro_imgui SYSTEM PUBLIC
    "${imgui_SOURCE_DIR}" "${imgui_SOURCE_DIR}/backends")
target_compile_definitions(spectro_imgui PUBLIC
    IMGUI_DISABLE_OBSOLETE_FUNCTIONS
    IMGUI_DISABLE_DEMO_WINDOWS)
target_compile_features(spectro_imgui PUBLIC cxx_std_17)
target_link_libraries(spectro_imgui PUBLIC spectro_vulkan spectro_glfw)
set_target_properties(spectro_imgui PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- miniaudio (optional) --------------------------------------------------------
# Like ImGui it is distributed as source to compile in.  It looks for
# PulseAudio / PipeWire, ALSA or JACK when the program runs, so building needs
# no audio development packages.
set(SPECTRO_HAVE_AUDIO OFF)
if(SPECTRO_WITH_AUDIO)
    spectro_fetch_sources(miniaudio "${SPECTRO_MINIAUDIO_URL}" ${SPECTRO_MINIAUDIO_SHA256})
    add_library(spectro_miniaudio STATIC "${miniaudio_SOURCE_DIR}/miniaudio.c")
    target_include_directories(spectro_miniaudio SYSTEM PUBLIC "${miniaudio_SOURCE_DIR}")
    # Only its device layer is used; leave out the decoders, mixer and so on.
    target_compile_definitions(spectro_miniaudio PUBLIC
        MA_NO_DECODING
        MA_NO_ENCODING
        MA_NO_GENERATION
        MA_NO_RESOURCE_MANAGER
        MA_NO_NODE_GRAPH
        MA_NO_ENGINE)
    target_link_libraries(spectro_miniaudio PUBLIC Threads::Threads ${CMAKE_DL_LIBS})
    if(APPLE)
        # Link Apple's audio frameworks directly rather than dlopen()ing them at
        # run time; they are always part of the macOS SDK.
        find_library(SPECTRO_COREFOUNDATION_FRAMEWORK CoreFoundation REQUIRED)
        find_library(SPECTRO_COREAUDIO_FRAMEWORK      CoreAudio      REQUIRED)
        find_library(SPECTRO_AUDIOTOOLBOX_FRAMEWORK   AudioToolbox   REQUIRED)
        target_compile_definitions(spectro_miniaudio PRIVATE MA_NO_RUNTIME_LINKING)
        target_link_libraries(spectro_miniaudio PUBLIC
            "${SPECTRO_COREFOUNDATION_FRAMEWORK}"
            "${SPECTRO_COREAUDIO_FRAMEWORK}"
            "${SPECTRO_AUDIOTOOLBOX_FRAMEWORK}")
    endif()
    if(UNIX)
        target_link_libraries(spectro_miniaudio PUBLIC m)
    endif()
    set_target_properties(spectro_miniaudio PROPERTIES POSITION_INDEPENDENT_CODE ON)
    set(SPECTRO_HAVE_AUDIO ON)
    message(STATUS "Audio output: miniaudio (fetched)")
else()
    message(STATUS "Audio output: disabled (SPECTRO_WITH_AUDIO=OFF)")
endif()

# --- GLSL -> SPIR-V compiler ---------------------------------------------------
find_program(SPECTRO_GLSLC NAMES glslc HINTS ENV VULKAN_SDK PATH_SUFFIXES bin)
find_program(SPECTRO_GLSLANG NAMES glslang glslangValidator HINTS ENV VULKAN_SDK PATH_SUFFIXES bin)
set(SPECTRO_SHADER_COMPILER_DEPENDS "")
if(SPECTRO_GLSLC)
    set(SPECTRO_SHADER_COMPILER "${SPECTRO_GLSLC}")
    set(SPECTRO_SHADER_COMPILER_KIND glslc)
    message(STATUS "Shader compiler: ${SPECTRO_GLSLC}")
elseif(SPECTRO_GLSLANG)
    set(SPECTRO_SHADER_COMPILER "${SPECTRO_GLSLANG}")
    set(SPECTRO_SHADER_COMPILER_KIND glslang)
    message(STATUS "Shader compiler: ${SPECTRO_GLSLANG}")
else()
    if(NOT SPECTRO_FETCH_MISSING)
        if(SPECTRO_HINT_PLATFORM STREQUAL "brew")
            message(FATAL_ERROR "No GLSL compiler found (try 'brew install glslang').")
        elseif(SPECTRO_HINT_PLATFORM STREQUAL "windows")
            message(FATAL_ERROR "No GLSL compiler found (install the Vulkan SDK, which has glslc).")
        else()
            message(FATAL_ERROR
                "No GLSL compiler found (try 'sudo apt install glslc' or 'glslang-tools').")
        endif()
    endif()
    # Build the reference compiler as a host tool: glslang's libraries with its
    # own CMake project, and its command-line program here, because glslang's
    # target for the program needs Python 3 to write one small header.  That
    # header is written by a CMake script instead.
    set(ENABLE_OPT             OFF CACHE BOOL "" FORCE)  # would need SPIRV-Tools
    set(ENABLE_HLSL            OFF CACHE BOOL "" FORCE)
    set(BUILD_EXTERNAL         OFF CACHE BOOL "" FORCE)
    set(GLSLANG_TESTS          OFF CACHE BOOL "" FORCE)
    set(GLSLANG_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
    set(ENABLE_GLSLANG_BINARIES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glslang
        URL "${SPECTRO_GLSLANG_URL}"
        URL_HASH SHA256=${SPECTRO_GLSLANG_SHA256}
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        EXCLUDE_FROM_ALL SYSTEM)
    FetchContent_MakeAvailable(glslang)

    set(_glslang_generated "${CMAKE_CURRENT_BINARY_DIR}/generated/glslang-standalone")
    set(_glslang_intrinsics "${_glslang_generated}/glslang/glsl_intrinsic_header.h")
    file(GLOB _glslang_extension_headers "${glslang_SOURCE_DIR}/glslang/ExtensionHeaders/*.glsl")
    add_custom_command(
        OUTPUT "${_glslang_intrinsics}"
        COMMAND "${CMAKE_COMMAND}"
            "-DINPUT_DIR=${glslang_SOURCE_DIR}/glslang/ExtensionHeaders"
            "-DOUTPUT=${_glslang_intrinsics}"
            -P "${CMAKE_CURRENT_LIST_DIR}/GlslangIntrinsicHeader.cmake"
        DEPENDS "${CMAKE_CURRENT_LIST_DIR}/GlslangIntrinsicHeader.cmake" ${_glslang_extension_headers}
        COMMENT "Generating glsl_intrinsic_header.h"
        VERBATIM)
    add_executable(spectro_glslang
        "${glslang_SOURCE_DIR}/StandAlone/StandAlone.cpp"
        "${_glslang_intrinsics}")
    # glslang sets its feature macros, and turns off RTTI and exceptions, for
    # its whole directory: compile its program with the same.
    get_directory_property(_glslang_definitions DIRECTORY "${glslang_SOURCE_DIR}" COMPILE_DEFINITIONS)
    get_directory_property(_glslang_options     DIRECTORY "${glslang_SOURCE_DIR}" COMPILE_OPTIONS)
    target_compile_definitions(spectro_glslang PRIVATE ${_glslang_definitions})
    target_compile_options(spectro_glslang PRIVATE ${_glslang_options})
    target_include_directories(spectro_glslang PRIVATE
        "${_glslang_generated}" "${glslang_SOURCE_DIR}/External")
    target_link_libraries(spectro_glslang PRIVATE
        glslang glslang-default-resource-limits Threads::Threads)
    if(WIN32)
        target_link_libraries(spectro_glslang PRIVATE psapi)
    endif()
    set(SPECTRO_SHADER_COMPILER "$<TARGET_FILE:spectro_glslang>")
    set(SPECTRO_SHADER_COMPILER_KIND glslang)
    set(SPECTRO_SHADER_COMPILER_DEPENDS spectro_glslang)
    message(STATUS "Shader compiler: building glslang from source")
endif()
