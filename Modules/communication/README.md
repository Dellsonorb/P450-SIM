配置timedatectl命令当前用户sudo免密

echo "username ALL=(ALL) NOPASSWD: /usr/bin/timedatectl set-time *" | sudo tee /etc/sudoers.d/timedatectl
sudo chmod 440 /etc/sudoers.d/timedatectl

username需要替换为真实用户名

C++代码调用

system("sudo timedatectl set-time \"2024-01-01 12:00:00\"");