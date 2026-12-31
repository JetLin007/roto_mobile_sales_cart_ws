sudo cp udev/99-cart.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger