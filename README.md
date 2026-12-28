*** UNI-Remote *** version 2026.12.28.1
 - An automated universal remote for the Lilygo T-Ember CC1101

Jus Godden 2026 (IR and Sub-Ghz engine adapted from Bruce firmware)
 
This Universal Remote has a feature that can be used when not knowing the exact make and model of a target device. This is achieved by automatically performing the same chosen function/button for every similar devices recorded in the storage.

There is also a fun “Sonic Probe” option, that when enabled, as long as the files are set up correctly for the SD Card, the firmware will play brief Doctor Who style sonic screwdriver like sounds when selecting menu items!  
  
Installation instructions: After flashing the firmware to the Lilygo T-Embed or installing using M5 Launcher. Also download and extract the "FILES_FOR_SD_CARD.zip". Place the extracted "remotes" folder onto the main/root directory of the SD Card.  

Youtube video example of the firmware in action... [https://youtu.be/Edhy551fb2Q](https://youtu.be/Edhy551fb2Q "https://youtu.be/Edhy551fb2Q")  

Regarding the automatic universal remote feature, for example, you can select “TV’s” and select “Off” and the app will send the “Off” signal for all the models in the database in the hope that one of the models in the database matches the target television.  
     
It will do this for either infrared controlled devices as well as rf/sub-ghz controlled devices.  
Unlike other applications that provide a similar automatic feature, as long as you have the correct files for the SD Card in place, it will support this feature for a much wider array of devices. And you can capture additional remotes and signals to quickly add them to this automatic universal remote feature.  
     
  If you do happen to know the exact model of the target device, you can select just the correct device from the database instead. Thus not needing to wait for the automatic universal remote feature to complete when you know exactly which brand or model to select.  
     
  It also gives the option to capture both IR or rf/Sub-Ghz signals/remotes and place then in the correct folder for also being triggered by the automatic universal remote features as long as the function or file is named appropriately.  
     
  To confirm that you have the correct function name or file name when creating or adding captured signals, there is both an “ir” and “sub-ghz” folder in “/remote/setings”.  
  Inside both those folders are setting files for the different types of devices.  
  They are standard editable text files. I may eventually add a text editor directly into a later version of the app, but for now, I recommend viewing or editing the settings files on a computer.  
     
  The names of the setting files in “/remotes/settings/ir” and “/remotes/settings/subghz/” correspond to the matching subfolders in both the “/remotes/ir” and “remotes/subghz” folders, which ar the names of each types of devices. If there is a missing setting for a particular types of devices, you can create a new settings file of the matching name to the folder. The contents of the existing setting files can be used as examples to learn what to enter into the files.  
  Inside the IR setting files it uses the button names inside the .ir files, while the inside of the rf/subghz setting files uses the file names of the .sub files. The subghz settings also allows for choosing parts of filenames of .sub files, such as all files, part of the file name, the start of file names or end of file names. It makes more sense when you look at the existing files as examples.  
     
  There are also some basic audio tools and signal generators to play on the subtle sonic screwdriver like theme. Such as a wav file player, dial tone player (yes, you can store and play back dtmf/dial tone phone numbers), an audio signal generator, a subghz signal generator and ultra signal generator.  
     
  When developing this application, the Infrared and rf/Sub-Ghz engine and file compatibility had started out with adapting sections of source code taken from the Bruce firmware.  
     
  As such, I have provided the license for the Bruce firmware in the licenses folder.  
  If anyone shares or forks the source code, please show respect to the Bruce firmware developers by also sharing the appropriate license.  
     
  At this stage, I still consider this application to be experimental and potentially has bugs that will become apparent in the wild. Thus I see it as too new, underdeveloped, crude and experimental in development to have anything yet that could be contribute back into the Bruce firmware project itself. I am aware that a similar automatic universal remote feature has been considered for Bruce for quite some time now. Thus this app could be seen as a very rough slow amateur independent proof of concept of what might be possible if the far more experienced micro controller developers working on the Bruce project were to implement a similar, but better written, feature.    
   
