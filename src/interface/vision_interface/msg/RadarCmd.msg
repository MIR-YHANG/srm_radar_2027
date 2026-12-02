bool trigger_vuln        # 触发一次双倍易伤（true 时串口节点自动把计数 +1）
uint8 password_cmd       # 密钥指令：0=不操作，1=修改己方密钥，2=提交破译的对方密钥
string password          # 6位字母或数字密钥
bool trigger_armor       # 触发一次装甲加固（true 时串口节点自动把计数 +1）
uint16 fortify_x         # 装甲模块坐标系下加固圆心 x（左下角原点，单位：mm）
uint16 fortify_y         # 装甲模块坐标系下加固圆心 y（左下角原点，单位：mm）
