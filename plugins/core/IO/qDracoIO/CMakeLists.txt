option( PLUGIN_IO_QDRACO "Install qDracoIO plugin to read & write DRC files" OFF )

if( PLUGIN_IO_QDRACO )
	project( QDRACO_IO_PLUGIN )

	find_package( Draco 1.5.3 REQUIRED )

	AddPlugin( NAME ${PROJECT_NAME} TYPE io )

	target_link_libraries( ${PROJECT_NAME} draco::draco )

	add_subdirectory( include )
	add_subdirectory( src )
	add_subdirectory( ui )

endif()
