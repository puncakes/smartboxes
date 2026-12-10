# cmake -DSRC=<dir> -DDST=<dir> -P copy_newer.cmake
# Copies files from SRC to DST only when missing or older at DST, so files saved next to the
# binary (e.g. a design re-saved over examples/x.json) are not clobbered by every build.
file(GLOB_RECURSE _files RELATIVE "${SRC}" "${SRC}/*")
foreach(_f IN LISTS _files)
  if("${SRC}/${_f}" IS_NEWER_THAN "${DST}/${_f}")
    get_filename_component(_dir "${DST}/${_f}" DIRECTORY)
    file(MAKE_DIRECTORY "${_dir}")
    file(COPY_FILE "${SRC}/${_f}" "${DST}/${_f}")
  endif()
endforeach()
