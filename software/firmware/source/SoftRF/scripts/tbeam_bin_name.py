Import("env")

env.Replace(PROGNAME="SoftRF-%s-tbeam" % env.GetProjectOption("custom_version"))