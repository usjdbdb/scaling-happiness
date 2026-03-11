# GitHub 上传说明

首次使用时，只需要执行一次：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\setup-github-remote.ps1 -RepoUrl https://github.com/<owner>/<repo>.git
```

之后每次提交并推送当前版本：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\push-current-version.ps1 -Message "上传到vofa数据异常"
```

说明：

- 当前脚本固定使用本机 Git 路径 C:\Program Files\Git\cmd\git.exe
- 当前默认分支为 master
- 第一次 push 时如果 GitHub 要求登录，请按系统提示完成一次认证；之后我就可以直接继续推送