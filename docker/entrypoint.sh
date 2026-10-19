#!/bin/bash
# コンテナ起動時に CycloneDDS 用のカーネル設定を適用する。
#
# CycloneDDS は docker/cyclonedds.xml で受信/送信バッファの下限に 10MB を要求する
# (SocketReceiveBufferSize min="10MB")。カーネルの net.core.*mem_max がこれより
# 小さいとバッファを確保できず、ノード生成が以下のエラーで失敗する:
#   rmw_create_node: failed to create domain, error Error
#
# docker-compose.yml で privileged: true かつ network_mode: host としているため、
# コンテナからこの設定を書き込める。設定値は 99-cyclonedds.conf が単一の情報源。

SYSCTL_CONF=/etc/sysctl.d/99-cyclonedds.conf

if ! sysctl -q -p "${SYSCTL_CONF}" 2>/dev/null; then
  echo "[entrypoint] 警告: ${SYSCTL_CONF} の適用に失敗しました。" >&2
  echo "[entrypoint]   privileged: true と network_mode: host が有効か確認してください。" >&2
  echo "[entrypoint]   画像トピックの取りこぼしやノード生成失敗の原因になります。" >&2
fi

# ROS 環境のセットアップはベースイメージのエントリポイントに任せる
exec /ros_entrypoint.sh "$@"
