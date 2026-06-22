idf_component_register(
    SRCS 
        "tmc2209.cpp"
    
    INCLUDE_DIRS 
        "."
    
    REQUIRES 
        freertos
        driver
        
    REQUIRES 
    freertos
    driver        
    FastAccelStepper
)