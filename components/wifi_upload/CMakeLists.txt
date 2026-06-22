idf_component_register(
    SRCS 
        "wifi_upload.c"
    
    INCLUDE_DIRS 
        "."
    
    REQUIRES 
        freertos
        driver
        
    REQUIRES 
    freertos
    driver
    esp_http_server  
    esp_wifi          
    nvs_flash         
)