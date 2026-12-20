# 开门解锁后的 RFID 盘点会话触发（app_order_task → driver_rfid，内部话题）
# 一次开门对应一次会话；同柜多个 action 合并为一次盘点（协议 v1.3 §4.2）。
# driver_rfid 收到后在 duration_ms 取货窗口内连续盘存，向 /cloud/rfid
# 发布 is_final=false 中间帧，窗口结束并多轮确认后发布 is_final=true 最终帧。
ProtocolHeader header
string task_id
string action_id            # 组内主动作
string transaction_id       # 同柜交易合并键（空则用 task_id+cabinet_id）
string cabinet_id
string[] action_ids         # 同柜关联的全部动作
string[] authorized_tags    # 订单授权 EPC（ActionParams.authorized_rfid_list）
uint32 duration_ms          # 取货窗口；0 时使用节点参数 session_duration_sec
