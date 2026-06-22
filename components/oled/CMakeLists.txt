idf_component_register(
    SRCS 
        "oled_dma.c"
    
    INCLUDE_DIRS 
        "."
    
    REQUIRES 
        freertos
        driver
        
    PRIV_REQUIRES 
        spi_flash
)