# 发布 GitHub Pages 在线文档

本仓库提供两种输出：`assets/docs/index.html` 可直接离线打开；GitHub Actions 把同一套
Markdown、图片与本地论文发布为在线站点。源文档只有一份，修改后两种输出保持一致。

## 首次启用

1. 提交并推送 `.github/workflows/static.yml`、`scripts/buildDocs.py`、
   `scripts/docs/prepareDocsSite.py` 和 `assets/docs/` 到 `main`。本文说明操作，不会自动替你推送。
2. 在 GitHub 仓库 **Settings → Pages → Build and deployment → Source** 选择 **GitHub Actions**。
   当前仓库使用 `assets/docs`，分支发布下拉框不能直接选任意子目录，因此采用 Actions 打包。
3. 在 **Actions → Publish documentation → Run workflow** 选择 `main`，或推送文档更新触发构建。
4. 等待 `build`、`deploy` 成功；Pages 设置页与工作流环境会显示实际地址。
   本仓库默认项目站点地址为 [LemperorD/pure-nav 文档](https://lemperord.github.io/pure-nav/)，
   启用并部署成功前该地址可能不存在；fork 后地址中的用户名、仓库名随之改变。
5. 保留 `github-pages` 环境的默认分支保护，只允许可信主分支部署。

以上设置依据 [GitHub Pages 官方发布说明](https://docs.github.com/en/pages/getting-started-with-github-pages/configuring-a-publishing-source-for-your-github-pages-site)。
需有仓库设置权限，账号与仓库可见性也需满足 Pages 的使用条件。流程不需要手工创建访问令牌。

## 工作流做了什么

`build` 检出代码、安装固定版本 Python-Markdown 与 Pandoc、生成门户并打包 `assets/docs`。
`deploy` 通过 `pages: write` 和 `id-token: write` 发布制品，权限只授予部署任务。
默认分支名不是 `main` 时，同时修改工作流中的触发分支和部署条件。

在线门户的文档链接保持站内 hash 路由，图片与本地 PDF 保留相对路径；指向 `src/`、`config/`
的链接改为本次部署 commit 的 GitHub 源码链接，避免只上传文档后出现路径越界 404。
离线 HTML 仍保留仓库本地路径。在线源码链接和未缓存的外部论文需要联网。

## 本地预览与发布前检查

```bash
python3 -m pip install Markdown==3.7 pypandoc-binary==1.15
export PATH="$(python3 -c 'import pathlib, pypandoc; print(pathlib.Path(pypandoc.get_pandoc_path()).parent)'):$PATH"
python3 scripts/buildDocs.py
python3 scripts/buildDocs.py --check
python3 scripts/docs/prepareDocsSite.py --repository LemperorD/pure-nav --ref main --output /tmp/pure-nav-docs-site
python3 -m http.server 8000 --directory /tmp/pure-nav-docs-site
```

打开 `http://localhost:8000/`。复制离线文档时保留整个 `assets/docs` 目录，才能同时携带图片和
本地论文；单独复制 `index.html` 只保证内嵌正文、样式、脚本可读。
出现 404 时检查工作流是否成功、入口文件是否位于制品根目录、Pages Source 是否选了 Actions。
若部署权限失败，检查仓库 Actions 策略和 `github-pages` 环境分支限制；不要通过扩大令牌权限绕过配置。
