project( QCC_IO_LIB )

add_library( ${PROJECT_NAME} SHARED )

include( cmake/GDALSupport.cmake )

add_subdirectory( include )
add_subdirectory( src )
add_subdirectory( ui )

option( OPTION_USE_DXF_LIB "Build with Ribbonsoft's DXF Lib (AutoCAD DXF files support)" ON )
option( OPTION_USE_SYSTEM_DXF_LIB "Use an installed dxflib (CMake package) instead of the bundled copy" OFF )

if( ${OPTION_USE_DXF_LIB} )
	if( ${OPTION_USE_SYSTEM_DXF_LIB} )
		# the installed dxflib must have the file name overloads of the bundled copy
		# (std::string for DL_Dxf::out, std::wstring for in/out with MSVC)
		find_package( dxflib 3.26 CONFIG REQUIRED )
		target_link_libraries( ${PROJECT_NAME} PRIVATE dxflib::dxflib )
		target_compile_definitions( ${PROJECT_NAME} PRIVATE CC_DXF_SUPPORT )
	else()
		set( DXF_LIB_DIR "extern/dxflib_cc_cmake" CACHE PATH "DXF lib path" )
		add_subdirectory( "${DXF_LIB_DIR}" )
		target_link_libraries( ${PROJECT_NAME} PRIVATE dxflib )
	endif()
endif()

option( OPTION_USE_SHAPE_LIB "Build with ShapeLib (SHP files support)" ON )
option( OPTION_USE_SYSTEM_SHAPE_LIB "Use an installed ShapeLib instead of the bundled copy" OFF )
if( ${OPTION_USE_SHAPE_LIB} )
	if( ${OPTION_USE_SYSTEM_SHAPE_LIB} )
		find_package( shapelib CONFIG REQUIRED )
		target_link_libraries( ${PROJECT_NAME} PUBLIC shapelib::shp )
	else()
		set( SHAPELIB_LIB_DIR "extern/shapelib" CACHE PATH "shapelib lib path" )
		add_subdirectory( "${SHAPELIB_LIB_DIR}" )
		target_link_libraries( ${PROJECT_NAME} PUBLIC shapelib )
	endif()
	target_compile_definitions( ${PROJECT_NAME} PUBLIC CC_SHP_SUPPORT )
endif()

target_link_libraries( ${PROJECT_NAME}
	PUBLIC
		QCC_DB_LIB
		Qt6::Concurrent
)

# fast_float (header only, submodule): fast and exact conversion of numbers for the ASCII filter
target_include_directories( ${PROJECT_NAME} PRIVATE extern/fast_float/include )

if( OPTION_USE_GDAL )
	target_link_GDAL( ${PROJECT_NAME} )
endif()

# Add custom preprocessor definitions
target_compile_definitions( ${PROJECT_NAME} PRIVATE QCC_IO_LIBRARY_BUILD )

set_target_properties( ${PROJECT_NAME} PROPERTIES
	AUTOUIC ON # FIXME Remove after everything has moved to targets and we can set it globally
	CXX_VISIBILITY_PRESET hidden
)

if ( BUILD_TESTING )
	add_subdirectory( test )
endif()

InstallSharedLibrary( TARGET ${PROJECT_NAME} )
