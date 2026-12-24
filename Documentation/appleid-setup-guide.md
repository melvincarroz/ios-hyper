# Apple ID & App Store 通用凭证配置指南

由于移植版 iOS 缺乏原厂硬件 SEP 安全隔区与设备出厂证书，**登录 Apple ID 与从 App Store 下载 App 必须使用您自己名下 Mac / 黑苹果导出的设备凭证**。

> [!WARNING]
> **切勿与他人共用或公开分享 `enrollment.snapshot` 和 `apns_identity.p12`！**
> 多台设备共用同一套凭证极易触发苹果服务端风控导致账号锁定。

---

## 第一步：在您自己的 Mac / 黑苹果上导出凭证

1. 确保该 Mac 已正常登录您的 Apple ID 与 App Store（建议先在 Mac App Store 免费下载任意一款 App 验证正常）。
2. 若需要生成独立 APNs 证书（`apns_identity.p12`），需确保该 Mac 处于关闭 SIP（`csrutil disable`）状态。
3. 运行通用导出脚本：
   ```bash
   bash tools/ios-hyper/appleid/export_appleid_creds_mac.sh
   ```
   导出完成后会在 `~/.config/hakios/appleid/` 生成（权限 `0600`）：
   - `enrollment.snapshot`：用于 App Store FairPlay 解密与下载
   - `apns_identity.p12`：用于系统级 Apple ID / APNs 推送

---

## 第二步：在构建机（Linux / WSL）导入凭证

将第一步生成的两个文件拷贝到构建机后，运行：

```bash
bash tools/ios-hyper/appleid/setup_appleid_credentials.sh \
  --enrollment /path/to/enrollment.snapshot \
  --apns-p12 /path/to/apns_identity.p12
```

脚本会自动校验文件并将其路径写入本地 `ios-hyper.conf`（仅保存在本机，不会提交到 Git）。

---

## 第三步：增量打包并刷入手机

```bash
ONLY=small ./ios-hyper-build.sh && ONLY=boot ./ios-hyper-build.sh
```

然后将生成的 `build/ios-hyper/out/boot_b-avb.img` 刷入手机的 `boot_b` 分区即可。

---

## 常见注意事项

1. **首次登录建议**：建议先用备用/测试 Apple ID 登录验证 App Store 下载正常。
2. **查找我的 iPhone（Find My）**：请保持关闭，避免因查找状态更改导致无法退出登录或触发风控。
3. **iCloud 大容量同步**：不建议开启全量 iCloud 照片或整机备份恢复；通讯录、备忘录等轻量数据可按需开启。
