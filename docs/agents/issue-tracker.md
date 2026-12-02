# Issue 跟踪：GitHub

本仓库的 issue 与 spec 存放在 GitHub Issues，统一使用 `gh` CLI 操作。

## 约定

- **语言**：issue 标题与正文、spec 等需求文档尽量使用简体中文。
- **创建 issue**：`gh issue create --title "..." --body "..."`。多行正文用 heredoc。
- **读取 issue**：`gh issue view <number> --json number,title,body,labels,comments`。
- **列出 issue**：`gh issue list --state open --json number,title,body,labels,comments --jq '[.[] | {number, title, body, labels: [.labels[].name], comments: [.comments[].body]}]'`，可按需加 `--label` / `--state` 过滤。
- **设为子 issue**：`gh issue create --parent <parent> ...`，或事后 `gh issue edit <parent> --add-sub-issue <child>`（`gh` 2.94+）。旧版：`gh api --method POST repos/<owner>/<repo>/issues/<parent>/sub_issues -F sub_issue_id=<child-db-id>`（数据库 id，见下方 **Blocking**）。不支持子 issue 时，在子 issue 正文顶部写 `Part of #<parent>`。
- **Blocking**：使用 GitHub 原生 issue 依赖。`gh issue create --blocked-by <n>,<n> ...` 或 `gh issue edit <child> --add-blocked-by <blocker>`（`gh` 2.94+）。旧版：`gh api --method POST repos/<owner>/<repo>/issues/<child>/dependencies/blocked_by -F issue_id=<blocker-db-id>`，其中 `<blocker-db-id>` 是阻塞 issue 的数值**数据库 id**（`gh api repos/<owner>/<repo>/issues/<n> --jq .id`，不是 `#number` 或 `node_id`）。不支持依赖时，在子 issue 正文顶部写 `Blocked by: #<n>, #<n>`。所有阻塞关闭后即视为 unblocked。
- **统计未关闭的阻塞者**：`gh api repos/<owner>/<repo>/issues/<n> --jq .issue_dependencies_summary.blocked_by`（仅未关闭；0 表示可开始）。`gh issue view <n> --json blockedBy` 也会列出已关闭的阻塞者，需过滤：`--jq '[.blockedBy.nodes[] | select(.state == "OPEN")] | length'`。
- **评论 issue**：`gh issue comment <number> --body "..."`
- **添加 / 移除标签**：`gh issue edit <number> --add-label "..."` / `--remove-label "..."`
- **关闭**：先用 `gh issue comment <number> --body "..."` 说明原因，再 `gh issue close <number>`。对已关闭的 issue，`gh issue close --comment` 会丢弃评论但仍以 0 退出。
- **推断仓库**：clone 内运行 `gh` 时会自动从 `git remote -v` 推断仓库。
- **只在本仓库提 issue**：不要向 `mattpocock/skills`（技能来源仓库）提 issue，除非你拥有它。在 fork 中 `gh` 可能默认指向 upstream 父仓库，因此每次会话第一次 `gh issue create` 前，用 `gh repo view --json nameWithOwner` 核对目标，若不是你的仓库先与用户确认。

## PR 作为 triage 入口

**PR 作为需求入口：否。** _（若本仓库把外部 PR 当作 feature request，改为 `yes`；`/triage` 会读这个标记。）_

设为 `yes` 时，PR 与 issue 走同一套标签和状态，使用对应的 `gh pr` 命令：

- **读取 PR**：`gh pr view <number>`，再 `gh pr view <number> --comments`（非 TTY 下 `--comments` 只打印评论、不含正文），diff 用 `gh pr diff <number>`。
- **列出待 triage 的外部 PR**：`gh api --paginate 'repos/{owner}/{repo}/pulls?state=open' --jq '.[] | select(.author_association | IN("OWNER","MEMBER","COLLABORATOR") | not) | {number, title, author: .user.login, author_association, labels: [.labels[].name]}'`。
- **评论 / 打标签 / 关闭**：`gh pr comment`、`gh pr edit --add-label`/`--remove-label`、`gh pr close`。

GitHub 的 issue 与 PR 共用同一编号空间，裸 `#42` 可能是两者之一：先用 `gh pr view 42` 解析，再回退 `gh issue view 42`。

## 当技能要求“发布到 issue tracker”

创建一个 GitHub issue。

## 当技能要求“获取相关 ticket”

按上方 **读取 issue** 操作。

## Wayfinding 操作

供 `/wayfinder` 使用。**map** 是一个带 `wayfinder:map` 标签的 issue，**child** issue 是它的 ticket。

- **Map**：单个 issue，带 `wayfinder:map` 标签，正文保存 Notes / Decisions-so-far / Fog。`gh issue create --label wayfinder:map`。
- **子 ticket**：通过 GitHub 子 issue 关联到 map（见 **设为子 issue**）。未启用子 issue 时，把子 issue 加入 map 正文的任务列表，并在子 issue 正文顶部写 `Part of #<map>`。标签：`wayfinder:<type>`（`research`/`prototype`/`grilling`/`task`）。认领后指派给驱动开发。
- **Blocking**：见上方 **Blocking**。
- **Frontier 查询**：列出 map 未关闭的子 issue（`gh issue list --state open`，限定为该 map 的子 issue / 任务列表），剔除有未关闭阻塞者（见 **统计未关闭的阻塞者**，或 `Blocked by` 行中的未关闭 issue）或已有 assignee 的；按 map 顺序取第一个。
- **认领**：`gh issue edit <n> --add-assignee @me`，即本次会话的第一次写操作。
- **解决**：`gh issue comment <n> --body "<answer>"`，然后 `gh issue close <n>`，再把上下文指针（要点 + 链接）追加到 map 的 Decisions-so-far。
