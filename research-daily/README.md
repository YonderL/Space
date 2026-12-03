# 研究日报更新方式

Dot 每天按北京时间在 `research-daily/entries/` 新建或更新当天的 `YYYY-MM-DD.json`。已有同日期文件时，合并当天的新增论文并保留已有内容。每篇论文在当天使用唯一、稳定的 `id`。

以 [2026-12-03.json](entries/2026-12-03.json) 为例。日报日期写入文件名和 `date`，论文首发日期写入 `published`。每篇论文填写 `id`、`topic`、`title`、`published`、`status`、`summary` 和原文 `url`。开放 PDF 使用可选字段 `pdf`，关键词使用可选字符串数组 `tags`。一期的说明写入可选字段 `note`。当日确认没有可收录的论文时，可以用空的 `papers` 数组并写一条 `note`。

| `topic` | 研究方向 |
| --- | --- |
| `vision-4d` | 4D 视觉基础模型 |
| `embodied-rsi` | 具身 RSI |
| `agentic-wam` | Agentic WAM |

用 `npm run daily:build` 校验数据。网站构建会按日期倒序生成 HTML、日期归档和方向筛选。日常更新提交对应的 JSON 文件即可，生成的 `public/research-daily.html` 由构建管理。
