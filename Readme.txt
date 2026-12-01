Run commands (From the very beginning):-

Open Command Prompt (or Anaconda Prompt) and create a isolated Python 3.10 virtual environment:
conda create -n pose2sim_env python=3.10 -y

conda activate pose2sim_env


Install PyTorch compiled for CUDA support:
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu121


Verify CUDA is accessible on your RTX 3050:
python -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"


Install Pose2Sim along with rtmlib for high-throughput ONNX/CUDA inference:
pip install pose2sim rtmlib ONNXRuntime-gpu


Install OpenSim via conda to ensure native C++ libraries link cleanly:
conda install -c opensim-org opensim -y


Create a main.py, then in the command prompt, run:
python -c "import Pose2Sim, shutil, pathlib; pkg_path = pathlib.Path(Pose2Sim.__file__).parent; demo_path = pkg_path / 'Demo_SinglePerson'; [shutil.copy(f, '.') if f.is_file() else shutil.copytree(f, f.name, dirs_exist_ok=True) for f in demo_path.iterdir()]"