#!/usr/bin/env python3
"""
每日研究推送 — 风环境下无人机路径规划
Daily Research Digest Generator

用法 (Usage):
  手动运行: python daily_research.py
  自动运行: 由 claude 定时任务每天 8:00 触发

输出 (Output):
  Obsidian Vault/Research Digest/YYYY-MM-DD 风环境无人机研究日报.md
"""

import os
import datetime


def get_vault_path():
    """查找 Obsidian vault 路径"""
    home = os.path.expanduser('~')
    # 主 vault 路径
    candidates = [
        os.path.join(home, 'OneDrive', 'Documents', 'Obsidian Vault'),
        os.path.join(home, 'Documents', 'Obsidian Vault'),
        os.path.join(home, 'Documents', 'Obsidian'),
    ]
    for p in candidates:
        if os.path.exists(os.path.join(p, '.obsidian')):
            return p
    # 回退: 遍历查找
    for root, dirs, files in os.walk(os.path.join(home, 'OneDrive')):
        if '.obsidian' in dirs:
            return root
    for root, dirs, files in os.walk(os.path.join(home, 'Documents')):
        if '.obsidian' in dirs:
            return root
    raise FileNotFoundError('找不到 Obsidian Vault！请手动指定路径。')


def create_daily_note(vault_path):
    """创建每日研究日报模板"""
    today = datetime.date.today()
    date_str = today.strftime('%Y-%m-%d')
    weekday = ['周一', '周二', '周三', '周四', '周五', '周六', '周日'][today.weekday()]

    digest_dir = os.path.join(vault_path, 'Research Digest')
    os.makedirs(digest_dir, exist_ok=True)

    note_path = os.path.join(digest_dir, f'{date_str} 风环境无人机研究日报.md')

    template = f"""---
date: {date_str}
weekday: {weekday}
tags: [研究日报, 无人机, 风环境, 路径规划]
---

# 风环境无人机路径规划 · 研究日报

> {date_str} {weekday}

---

## 📄 今日新论文

<!-- CLAUDE_TODO: 搜索 arXiv, CNKI, IEEE, ScienceDirect 上今天/本周的新论文 -->

### 中文论文 (CNKI/知网)

_今日未检索到新论文_

### 英文论文 (arXiv/IEEE/ScienceDirect)

_今日未检索到新论文_

---

## 🔬 研究前沿动态

<!-- CLAUDE_TODO: 搜索研究进展、新方法、新数据集 -->

_待检索_

---

## 📊 项目进展

- [ ] 阅读论文
- [ ] 改进算法
- [ ] 运行实验
- [ ] 撰写论文

---

## 💡 灵感与笔记

_今天的新想法..._

---

## 🔗 相关链接

- [[风环境下无人机路径规划 文献综述]]
- [[大创论文大纲]]
- [[实验记录]]

---

> 自动生成于 {date_str} | [Steven-washingmac/daiso](https://github.com/Steven-washingmac/daiso)
"""

    # 如果今天已经存在，不覆盖
    if os.path.exists(note_path):
        print(f'[跳过] 今日日报已存在: {note_path}')
        return note_path

    with open(note_path, 'w', encoding='utf-8') as f:
        f.write(template)

    print(f'[创建] {note_path}')
    return note_path


if __name__ == '__main__':
    vault = get_vault_path()
    print(f'Obsidian Vault: {vault}')
    note = create_daily_note(vault)
    print(f'日报: {note}')
