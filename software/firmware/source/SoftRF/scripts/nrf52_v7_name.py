Import("env")

env.Replace(PROGNAME="SoftRF-%s-nrf52-v7" % env.GetProjectOption("custom_version"))