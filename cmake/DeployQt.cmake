find_package( Qt6
	COMPONENTS
		Core
	REQUIRED
)

get_target_property( qmake_location Qt6::qmake IMPORTED_LOCATION )
get_filename_component( qt6_bin_dir ${qmake_location} DIRECTORY )

# Conda (+pixi) Qt 6.9 to 6.10
# on Windows keeps windeployqt in Library/lib/qt6/bin with no
# qt6.conf next to it. When ON, windeployqt is pointed at the qtpaths6.exe from
# Library/bin, which is installed next to the qt6.conf.
# this is fixed upstream in 6.12 https://github.com/conda-forge/qt-main-feedstock/pull/417
# and 6.11.2 https://github.com/conda-forge/qt-main-feedstock/pull/418
option( OPTION_DEPLOY_QT_CONDA "Use the conda qtpaths6.exe with windeployqt (conda/pixi Qt on Windows)" OFF )

if ( NOT OPTION_DEPLOY_QT )
	# the applications are installed without their dependencies (see DeployQt)
	if ( APPLE )
		find_program( mac_deploy_qt macdeployqt HINTS "${qt6_bin_dir}" )

		if( NOT EXISTS "${mac_deploy_qt}" )
			message( FATAL_ERROR "macdeployqt not found in ${qt6_bin_dir}" )
		endif()
	elseif( WIN32 )
		find_program( win_deploy_qt windeployqt HINTS "${qt6_bin_dir}" )

		if( NOT EXISTS "${win_deploy_qt}" )
			message( FATAL_ERROR "windeployqt not found in ${qt6_bin_dir}" )
		endif()
	endif()
else()
	if (WIN32)
		if( NOT EXISTS "${WINDEPLOYQT_EXECUTABLE}" )
			message( FATAL_ERROR "WINDEPLOYQT_EXECUTABLE is not defined or points to a file that does not exist" )
		endif()
		set(win_deploy_qt ${WINDEPLOYQT_EXECUTABLE})
	endif()
endif()

if( WIN32 AND OPTION_DEPLOY_QT_CONDA )
	# The qtpaths6.exe from Library/bin find the Qt paths correctly (the
	# qt6.conf is next to it).
	set( conda_qtpaths "$ENV{CONDA_PREFIX}/Library/bin/qtpaths6.exe" )
	if( EXISTS "${conda_qtpaths}" )
		set( win_deploy_qt_extra_args --qtpaths "${conda_qtpaths}" )
	endif()
endif()

function( DeployQt )
	if ( NOT APPLE AND NOT WIN32 )
		return()
	endif()

	cmake_parse_arguments(
			DEPLOY_QT
			""
			"TARGET;DEPLOY_PATH"
			""
			${ARGN}
	)

	if( NOT DEPLOY_QT_DEPLOY_PATH )
		message( FATAL_ERROR "DeployQt: DEPLOY_PATH not set" )
	endif()

	# For readability
	set( deploy_path "${DEPLOY_QT_DEPLOY_PATH}" )

	if( NOT OPTION_DEPLOY_QT )
		# The application is installed like on Linux (install_ext), its dependencies
		# are found where they are installed (e.g. by a package manager)
		return()
	endif()

	message( STATUS "Installing ${DEPLOY_QT_TARGET} to ${deploy_path}" )

	get_target_property( name ${DEPLOY_QT_TARGET} NAME )

	if ( APPLE )
		set( app_name "${name}.app" )
		if (CMAKE_CONFIGURATION_TYPES)
			set(app_path "${CMAKE_CURRENT_BINARY_DIR}/$<CONFIG>/${app_name}")
			set(temp_dir "${CMAKE_CURRENT_BINARY_DIR}/$<CONFIG>/deployqt")
		else ()
			set(app_path "${CMAKE_CURRENT_BINARY_DIR}/${app_name}")
			set(temp_dir "${CMAKE_CURRENT_BINARY_DIR}/deployqt")
		endif ()
		set( temp_app_path "${temp_dir}/$<CONFIG>/${app_name}" )

		add_custom_command(
			TARGET ${DEPLOY_QT_TARGET}
			POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E remove_directory "${temp_dir}"
			COMMAND ${CMAKE_COMMAND} -E make_directory "${temp_dir}"
			COMMAND ${CMAKE_COMMAND} -E copy_directory ${app_path} ${temp_app_path}
			COMMAND "${mac_deploy_qt}"
				${temp_app_path}
				-verbose=1
			VERBATIM
		)

		install(
			DIRECTORY ${temp_app_path}
			DESTINATION "${deploy_path}"
			USE_SOURCE_PERMISSIONS
		)
	elseif( WIN32 )
		set( app_name "${name}.exe" )
		if( CMAKE_CONFIGURATION_TYPES )
			set( app_path "${CMAKE_CURRENT_BINARY_DIR}/$<CONFIG>/${app_name}" )
			set( temp_dir "${CMAKE_CURRENT_BINARY_DIR}/$<CONFIG>/deployqt" )
		else()
			set( app_path "${CMAKE_CURRENT_BINARY_DIR}/${app_name}" )
			set( temp_dir "${CMAKE_CURRENT_BINARY_DIR}/deployqt" )
		endif()
		set( temp_app_path "${temp_dir}/${app_name}" )

		set( deploy_qt_options
			--no-compiler-runtime
			--no-quick-import
			--no-system-d3d-compiler
			--openglwidgets
			--concurrent
			--verbose=1
		)

		add_custom_command(
			TARGET ${DEPLOY_QT_TARGET}
			POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E remove_directory "${temp_dir}"
			COMMAND ${CMAKE_COMMAND} -E make_directory "${temp_dir}"
			COMMAND ${CMAKE_COMMAND} -E copy ${app_path} ${temp_app_path}
			COMMAND "${win_deploy_qt}"
				${temp_app_path}
				${deploy_qt_options}
				${win_deploy_qt_extra_args}
			VERBATIM
		)

		if( NOT CMAKE_CONFIGURATION_TYPES )
			install(
				DIRECTORY ${temp_dir}/
				DESTINATION ${deploy_path}
			)
		else()
			install(
				DIRECTORY ${temp_dir}/
				CONFIGURATIONS Debug
				DESTINATION ${deploy_path}_debug
			)

			install(
				DIRECTORY ${temp_dir}/
				CONFIGURATIONS Release
				DESTINATION ${deploy_path}
			)

			install(
				DIRECTORY ${temp_dir}/
				CONFIGURATIONS RelWithDebInfo
				DESTINATION ${deploy_path}_withDebInfo
			)
		endif()
	endif()
endfunction()

unset( qmake_location )
unset( qt6_bin_dir )
