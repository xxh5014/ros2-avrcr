file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    "*.cpp"
)

# 🔥 关键：用当前目录名作为库名，自动生成
get_filename_component(LIB_NAME ${CMAKE_CURRENT_SOURCE_DIR} NAME)
add_library(${LIB_NAME} ${USER_SOURCES})

target_include_directories(${LIB_NAME} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_compile_features(${LIB_NAME} PUBLIC cxx_std_17)

# 把库名传给父级
set(USER_LIB_NAME ${LIB_NAME} PARENT_SCOPE)