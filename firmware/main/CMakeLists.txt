idf_component_register(SRCS "mainp.cpp"
                    INCLUDE_DIRS ".")
if(COMUNICACION_BT)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE COMUNICACION_BT=1)
endif()
