set(nb_iot_examples
    nb-iot-terrestrial-example
    nb-iot-ntn-leo-example
    nb-iot-ntn-geo-example
)

foreach(
  example
  ${nb_iot_examples}
)
  build_lib_example(
    NAME ${example}
    SOURCE_FILES ${example}.cc
    LIBRARIES_TO_LINK
      ${libnb-iot}
      ${libapplications}
  )
endforeach()
