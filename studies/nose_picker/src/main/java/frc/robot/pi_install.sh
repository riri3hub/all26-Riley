export SSHPASS="raspberry" # This password should not change
PI_IP="10.1.0.30" # Change this depending on your pi's ip
# Change this to the path you have to the supervisor folder
SUPERVISORD_PATH="/Users/rileyharris/Documents/GitHub/all26-Riley/raspberry_pi/supervisor"

{
    # Check connection
    ping -c 3 "$PI_IP" &&
    sshpass -e ssh "pi@$PI_IP" "ping -c 3 8.8.8.8" &&
    echo "Connections successful!" 
} &&
{
    # Update the Pi
    sshpass -e ssh -t "pi@$PI_IP" "
        sudo apt update -y &&
        sudo apt upgrade -y
    " &&
    echo "Pi update successful!"
} &&
{
    # Install Pi Camera Support
    sshpass -e ssh -t "pi@$PI_IP" "
        sudo apt install -y libcamera-dev &&
        sudo apt install -y python3-picamera2  
    " &&
    echo "Pi camera support successful!"
} &&
{
    # Set up Python
    sshpass -e ssh "pi@$PI_IP" "
        python -m venv --system-site-packages ./env  
    " &&
    echo "Virtual environment successful!" &&
    sshpass -e ssh "pi@$PI_IP" "
        source ./env/bin/activate &&
        python -m pip install numpy &&
        python -m pip install opencv-python &&
        python -m pip install robotpy &&
        python -m pip install robotpy-apriltag &&
        python -m pip install robotpy-cscore &&
        mkdir -p ~/pip_tmp &&
        TMPDIR=/home/pi/pip_tmp python -m pip install ultralytics
    " &&
    echo "Install libraries successful!"
} &&
{
    # Install Supervisord
    cd "$SUPERVISORD_PATH" &&
    sshpass -e scp supervisord.conf "pi@$PI_IP:/tmp" &&
    echo "Copy successful!" &&
    sshpass -e ssh -t "pi@$PI_IP" "
        sudo apt install -y supervisor &&
        sudo mv /tmp/supervisord.conf /etc/supervisor &&
        sudo systemctl restart supervisor
    " &&
    echo "supervisord install successful!" &&
    sshpass -e ssh "pi@$PI_IP" "supervisorctl status"
} 

echo "Go through and check if everything finished, then deploy code. "
echo 'There should be seven "successful!" messages.'