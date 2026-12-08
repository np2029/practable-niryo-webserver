# this script should be ran EXACTLY ONCE to setup everything.
# It will setup the python vritual environment in the correct directory

echo "updating apt-get..."
sudo apt-get update

# check if python installed
echo "checking for python install..."
if command -v python3; 
then
echo "python3 install found at" $(command -v python3)
else
# if not, install it
echo "python3 install not found: installing..."
sudo apt-get install python3


# check if pip installed
echo "checking for python install..."
if command -v pip; 
then
echo "pip install found at" $(command -v pip)
else
echo "pip install not found: installing..."
python3 -m ensurepip --upgrade

# check and install net-tools
echo "checking for ifconfig install..."
if command -v ifconfig; 
then
echo "ifconfig install found at" $(command -v ifconfig)
else
echo "ifconfig install not found: installing..."
sudo apt-get install net-tools

# create venv
# navigate to correct directory
cd ../
python -m venv venv
# pip install numpy
./venv/bin/python -m pip install numpy
# pip install pyniryo
./venv/bin/python -m pip install pyniryo
# pip install websockets
./venv/bin/python -m pip install websockets

# setup complete, run the project
cd resources
./run.sh