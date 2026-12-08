# 无可用 Wi-Fi 时启用热点

在使用 NetworkManager 的香橙派上，执行安装脚本并输入热点密码：

```bash
read -r -s -p '热点密码：' iir_hotspot_password
printf '\n'
printf '%s\n' "$iir_hotspot_password" | sudo bash deploy/configure-wifi-hotspot.sh
unset iir_hotspot_password
```

脚本使用 `wlan0` 和安装时的主机名创建热点配置。密码需为 8 至 63 位。热点使用 2.4 GHz 和 RSN，网关地址是 `10.42.0.1`。`opi-mom` 的实测广播类型为 WPA2/WPA3。脚本不会主动断开当前连接。已有同名热点配置时，脚本会停止并报错。

热点的自动连接优先级为 `-999`。当无线设备空闲且其他可自动连接的已保存 Wi-Fi 不可用时，NetworkManager 可以启动热点。热点启动后，NetworkManager 不会自动切回新出现的 Wi-Fi。主机名改变后，热点名称不会自动更新。

`opi-mom` 实测从热点切回 `Redmi_5G` 时无线关联超时。关闭并重新打开无线电后，原 Wi-Fi 才恢复。不要依赖该板的 Web 页面从热点切换 Wi-Fi；需要通过串口或其他管理通道处理。热点客户端连接和 DHCP 尚未验证。

连接热点后，访问 `http://10.42.0.1:8080/`。如果启用了强制 HTTPS 跳转，需要访问该板证书覆盖的主机名，且客户端需要信任签发证书的 CA。热点和固定地址本身不会让浏览器信任 HTTPS 证书。

部署脚本不修改已有热点配置。需要修改热点名称或密码时，应先检查目标板的 NetworkManager 连接配置。
