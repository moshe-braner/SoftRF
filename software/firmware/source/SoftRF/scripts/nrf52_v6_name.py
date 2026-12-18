Import("env")

env.Replace(PROGNAME="SoftRF-%s-nrf52-v6" % env.GetProjectOption("custom_version"))