idf_component_register(
    SRCS 
        "buttons.c"
    
    INCLUDE_DIRS 
        "."
    
    REQUIRES 
        freertos
        driver
        
    PRIV_REQUIRES 
        spi_flash
        
    LDFRAGMENTS 
        "ld/memory.ld"
        "ld/sections.ld"
)