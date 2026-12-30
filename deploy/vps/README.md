# VPS 信令、TURN 与静态 Web

`deploy/vps/` 提供可启动的 Docker Compose 开发/生产栈：Python FastAPI 信令服务、coturn STUN/TURN、Caddy HTTPS/WSS 反向代理，以及同源托管的 `web/` 静态资源。

## 目录

- `signaling/`：FastAPI 信令服务与 pytest 测试；
- `coturn/`：coturn 配置模板与 entrypoint；
- `proxy/`：Caddy 开发/生产配置；
- `scripts/`：开发环境 `.env` 生成与启停脚本；
- `docker-compose.yml`：公共服务定义；
- `docker-compose.dev.yml` / `docker-compose.prod.yml`：环境覆盖；
- `.env.example`：所有可配置项与占位符，不含真实密钥。

## 开发环境启动

```bash
cd deploy/vps
bash scripts/gen-dev-env.sh      # 生成随机密钥和 mode 600 的 .env
bash scripts/dev-up.sh           # docker compose -f docker-compose.yml -f docker-compose.dev.yml up -d --build
```

启动后：

- 控制台与静态资源：<https://localhost:8443/>（自签证书，浏览器需信任或继续访问）；
- 健康检查：<https://localhost:8443/healthz>；
- 信令 WebSocket：`wss://localhost:8443/ws`；
- coturn：UDP/TCP 3478，TLS 5349，relay 10000–20000（host network）。

首次启动时信令服务生成一次性 admin 配对码，写入容器内 `/var/lib/signaling/admin-pairing-code`（mode 600）：

```bash
docker compose -f docker-compose.yml -f docker-compose.dev.yml exec signaling cat /var/lib/signaling/admin-pairing-code
```

使用该码在浏览器控制台完成第一次配对后，码立即失效且文件被删除；admin 随后通过 `/api/admin/pairing-codes` 生成 5 分钟有效的一次性 operator/viewer 码。

> 当前基础阶段由信令服务在首次启动时生成 admin 引导码，并以 0600 权限写入信令容器的本地文件；机器人侧生成/注册配对码要等 AV/Data 节点接入后迁移，配对码的一次性、5 分钟过期和 admin 引导规则保持不变。

停止：

```bash
bash scripts/dev-down.sh          # 保留卷；加 -v 会清空配对码与证书卷
```

## 生产环境

1. 复制 `.env.example` 为 `.env` 并填入真实密钥（`openssl rand -hex 32`）、机器人端点密钥、域名与证书路径；
2. 把证书放到 `deploy/vps/certs/turn.crt`、`turn.key`；
3. 使用 `docker compose -f docker-compose.yml -f docker-compose.prod.yml up -d --build`；
4. Caddy 在 80/443 上提供 HTTPS/WSS 并反代到 signaling:8000；`SITE_ADDRESS` 设置生产域名。

生产环境必须使用有效证书；`TURN_ALLOW_SELF_SIGNED` 只允许开发环境为 1。

## 协议与安全要点

- WebSocket 使用 JSON 消息：`hello` → `auth` → `ready`，随后中继 `offer` / `answer` / `candidate` / `bye`，错误统一为 `{"type":"error","error":"..."}`；
- AV 视频拒绝/重连补充：第 5 个观众由 AV 节点在创建 PeerConnection 前拒绝，设备回 `bye`（带 `reason:"busy"`、`max_viewers:4`）；libdatachannel 0.24.1 不支持既有 PC 的 ICE restart，设备对 `ice_restart:true` 的 offer 回 `ice_restart_result`（`ok:false`、`reason:"ice_restart_not_supported"`、`fallback:"full_rebuild"`），只有设备可发该类型，`hub.py` 转发 `reason`/`fallback`/`ok`/`max_viewers` 字段；
- 浏览器使用一次性配对码或 15 分钟 session JWT；JWT 绑定 `session_id` / `role` / `robot_id`；角色变更、踢出立即吊销；
- 设备用 `device_id` + 长期密钥对服务器 challenge 做 HMAC-SHA256，密钥不进入浏览器；
- 角色：`viewer` 只读（最多 4 个）、`operator`（最多 1 个）、`admin` 可管理会话；
- 心跳：10 秒一次 ping，30 秒无响应结束会话；端点 15 秒无心跳标记 offline；
- TURN 使用 `use-auth-secret` 和 TURN REST 风格 HMAC-SHA1 临时凭据，1 小时 TTL；只通过 `ready` 下发给已认证会话；
- `SIGNALING_ALLOWED_ORIGINS` 是 origin 白名单；非 localhost 的 HTTP origin 会在配置校验时被拒绝；
- 仓库和镜像不包含任何真实密钥；`.env`、证书和运行时配对码文件被 `.gitignore` 排除。

## 验证

```bash
python -m pytest deploy/vps/signaling/tests -q
curl -k https://localhost:8443/healthz
curl -k https://localhost:8443/
```

`signaling/tests/test_signaling.py` 覆盖 admin 引导与配对码一次性/过期、角色权限与踢出、JWT 过期、设备注册与中继、TURN HMAC、origin 白名单、心跳与端点 offline、静态资源同源加载。
## 镜像版本与回滚（票 23）

信令镜像按 tag 构建并部署，回滚只切 tag、不重建、不删除持久卷：

```bash
cd deploy/vps
bash scripts/release.sh v1 dev          # 构建 robot-webrtc-signaling:v1 并 up -d
bash scripts/release.sh v2 prod         # 生产模式（prod compose）
bash scripts/rollback.sh                # 回到 .release_previous 记录的 tag
bash scripts/rollback.sh v1 prod        # 或显式指定 tag/mode
```

- `docker-compose.yml` 中 signaling 使用 `robot-webrtc-signaling:${ROBOT_VPS_IMAGE_TAG:-local}`，
  coturn/caddy 保持固定版本镜像（`coturn/coturn:4.6.3`、`caddy:2.8.4`）；`.env.example`
  含 `ROBOT_VPS_IMAGE_TAG=local`。
- 发布/回滚脚本在 `deploy/vps/.release_current` / `.release_previous` 记录 `<tag> <mode>`
  （`deploy/vps/.gitignore` 排除，不入库）；无参数 `rollback.sh` 回到上一条记录并沿用其
  dev/prod 模式，不会把 prod 部署误切到 dev compose；显式 `rollback.sh <tag> [dev|prod]`
  仍可覆盖。`rollback.sh` 使用 `up -d --no-build`，不会执行 `down -v`，因此
  `signaling_data`（配对码/JWT 状态）、`coturn_certs`、`caddy_data` 与 `caddy_config`
  持久卷保持不变。
- 生产环境仍需有效证书与 `.env` 中的真实密钥（仅部署环境注入，不入库）。
