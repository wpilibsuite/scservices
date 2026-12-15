install(
    FILES radiodaemon.service powerdistribution.service expansionhubdaemon.service
    DESTINATION lib/systemd/system
)

# Enable all three services when the image build runs systemctl preset-all.
install(FILES 80-scservices.preset DESTINATION lib/systemd/system-preset)
