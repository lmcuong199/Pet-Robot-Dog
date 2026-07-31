set(srcs
    main.c
    servo.c
    speech_commands_action.c
    webui.c
    dfplayer.c
    )

set(requires
    hardware_driver
    driver
    esp_wifi
    esp_netif
    esp_event
    nvs_flash
    esp_http_server
    )

idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS include
                       REQUIRES ${requires})

component_compile_options(-w)