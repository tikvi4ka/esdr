##Required tools
for VHDL simulation: 
- GHDL
- GTKWave
- Git
- VS Code

recommended VS Code extensions: 
- TerosHDL
- VHDL

##Setup
###Windows
Download and install ghdl and GTKWave, then make sure the resp bin folders are added to the system `Path` environment variable. Restart VS Code/the terminal and check 
```bash
ghdl --version
gtkwave --version
```

###Linux
GHDL and GTKWave are available through the system package manager so you don't need to do any manual PATH setup. However if you downloaded them manually make sure to add the folders containing the executable to PATH e.g:
```bash
export PATH="$PATH:/path/to/ghdl/bin"
export PATH="$PATH:/path/to/gtkwave/bin"
```
 and add the lines to your shell config to make it permanent. Then restart the terminal and check with 
 ```bash
 source ~/.bashrc
 source ~/.zshrc
 ```