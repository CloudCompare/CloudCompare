cmake_minimum_required(VERSION 3.16)
project(dxflib VERSION 3.26.4 LANGUAGES CXX)

add_library(${PROJECT_NAME} STATIC)

IF(WIN32) # Should not be usefull with static build
	SET(RC ${CMAKE_CURRENT_LIST_DIR}/../dxflib/dxflib.rc)
ENDIF()

target_sources( ${PROJECT_NAME}
	PRIVATE
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_attributes.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_codes.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_creationadapter.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_creationinterface.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_dxf.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_dxf.cpp
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_entities.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_exception.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_extrusion.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_writer.h
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_writer_ascii.cpp
		${CMAKE_CURRENT_LIST_DIR}/../dxflib/src/dl_writer_ascii.h
		${RC}
)

target_include_directories(dxflib PUBLIC
	${CMAKE_CURRENT_LIST_DIR}/../dxflib/src
)

set_target_properties( ${PROJECT_NAME} PROPERTIES
	AUTOMOC OFF
	AUTORCC OFF
	AUTOUIC OFF
)

target_compile_definitions(${PROJECT_NAME}
	PUBLIC
		CC_DXF_SUPPORT
	PRIVATE
		DXFLIB_LIBRARY
)
