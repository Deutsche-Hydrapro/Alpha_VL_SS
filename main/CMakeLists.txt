idf_component_register(
    SRCS
        "main.c" 			# REV 1.0.6
        "mode_manager.c" 	# REV 1.0.6
        "inputs.c" 			# REV 1.0.3
        "actuator.c" 		# REV 1.0.7
        "sensors.c" 		# REV 1.0.5
        "health.c" 			# REV 1.0.1
    INCLUDE_DIRS
        "."
    REQUIRES
        # add esp-idf components here if you need them explicitly later
        # e.g. "driver" "esp_timer"
        
)