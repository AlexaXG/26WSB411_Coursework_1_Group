# 26WSB411_Coursework_1_Group

**HOW TO USE GITUHB:**

set up git on your pc by copy pasting these into your linux terminal:

1. git config --global user.name "Your Name"
2. git config --global user.email "your-github-email@example.com"

Clone the repository onto your machine: (you can do this once if its your own pc or do this every session on the lab pc)

1. cd ~/WSB411/src
2. git clone https://github.com/AlexaXG/26WSB411_Coursework_1_Group.git

This needs to be ran every session regardless:

1. cd ~/WSB411/src/26WSB411_Coursework_1_Group  
2. git pull
3. cd ~/wsb411
4. conda deactivate
5. colcon build
6. source ~/wsb411/install/setup.bash
7. // make your edits to the files //

When you're ready to reupload to the repo and commit your changes (do this often please **AND BEFORE YOU LOG OFF**):

1. cd ~/WSB411/src/26WSB411_Coursework_1_Group
2. git add .
3. git commit -m "Message describing what you changed" // please write something useful
4. git pull
5. git push
6. git status //just check what's changed



Useful git commands:

If you want to undo a commit, **AS LONG AS ITS NOT PUSHED TO THE GITHUB** follow these steps:
1. git log --oneline //find the commit you're looking for
2. git reset --soft HEAD~1 //undoes last commit but keeps your changes
3. git reset --hard HEAD~1 //undoes last commit and throws away changes
4. git commit --amend -m "Better message" //amends the last commits message

If it's pushed to the github already:
1. git log --oneline //find the hash of the commit you're looking for
2. git revert hash //replace "hash" with the hash from above ^
3. git push

cd ~/wsb411/src/26WSB411_Coursework_1_Group/src/my_lidar_control/my_lidar_control

