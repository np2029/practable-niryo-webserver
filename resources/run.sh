# this script runs the networking commands needed, then runs pyWebSever.py within the correct venv

# run network commands (with sudo)
sudo ifconfig eth1 169.254.0.1 broadcast 169.254.255.255 netmask 255.255.0.0

# use venv as source to run pyWebServer.py
../venv/bin/python ../pyWebServer.py