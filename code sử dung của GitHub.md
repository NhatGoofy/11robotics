code sử dung của GitHub

đầu tiên trong file phải sử dung lệnh này **TRƯỚC:**

**1**.**$env:Path = \[Environment]::GetEnvironmentVariable("Path", "Machine") + ";" + \[Environment]::GetEnvironmentVariable("Path", "User")**



**where.exe git**



**git --version**

\*\*\*các lệnh chỉ việc them vào:\*\*

git config --global user.name "Nhat Hua"

git config --global user.email "emailcuaban@gmail.com"







**2.git init**



(1); từ working space -> stage area = **git add.** ( lưu ý file sửa sẽ đại diện là M, file mới đại diện là A)

(2); từ stage space -> git local = **git commit-m" đặt tên"**

(3); từ git local -> working space = **git checkout+ tên file**



cách để đẩy file git local lên file GitHub trên mạng

&#x20;**git push + tên file trên mạng + master**

cách để người cộng tác còn lại có thể kết nối tới **file GitHub**:

**git clone**

**1 phần lưu ý:** để người cộng tác viên còn lại lấy file trên web thì cần sử dung lệnh:

**git pull+ tên file+ master**







**MUỐN KẾT NỐI FILE FOLDER ĐẾN RESPOSITORIES**

&#x20;**git remote add origin \[URL]**

&#x09;

