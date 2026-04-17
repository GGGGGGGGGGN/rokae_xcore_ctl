#!/usr/bin/env python3
"""
将 traj 文件夹下所有 .npz 轨迹文件转换为 .csv，供 C++ 程序读取。
每个 csv 包含: t, q_ref1~7, dq_ref1~7, ddq_ref1~7
"""
import os
import zipfile
import struct
import glob

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

def read_npy_from_zip(z, name):
    """从 npz (zip) 中读取一个 npy 数组，不依赖 numpy。"""
    raw = z.read(name)
    # npy v1.0 header
    header_len = struct.unpack('<H', raw[8:10])[0]
    header_str = raw[10:10+header_len].decode('latin1').strip()
    # 解析 shape
    # header 格式: {'descr': '<f8', 'fortran_order': False, 'shape': (15000, 7), }
    shape_start = header_str.index("'shape': (") + len("'shape': (")
    shape_end = header_str.index(")", shape_start)
    shape_str = header_str[shape_start:shape_end].strip()
    if shape_str.endswith(","):
        shape_str = shape_str[:-1]
    shape = tuple(int(x.strip()) for x in shape_str.split(",") if x.strip())
    
    total = 1
    for s in shape:
        total *= s
    
    offset = 10 + header_len
    values = struct.unpack_from(f'<{total}d', raw, offset)
    
    # reshape to 2D list
    if len(shape) == 1:
        return [values], shape  # wrap as single-column for uniform handling
    else:
        rows = shape[0]
        cols = shape[1]
        data = []
        for r in range(rows):
            data.append(values[r*cols:(r+1)*cols])
        return data, shape

def convert_one(npz_path, csv_path):
    z = zipfile.ZipFile(npz_path, 'r')
    
    t_data, t_shape = read_npy_from_zip(z, 't.npy')
    q_data, _ = read_npy_from_zip(z, 'q_ref.npy')
    dq_data, _ = read_npy_from_zip(z, 'dq_ref.npy')
    ddq_data, _ = read_npy_from_zip(z, 'ddq_ref.npy')
    z.close()
    
    n_rows = len(q_data)
    
    with open(csv_path, 'w') as f:
        # header
        cols = ["t"]
        for j in range(1, 8):
            cols.append(f"q_ref{j}")
        for j in range(1, 8):
            cols.append(f"dq_ref{j}")
        for j in range(1, 8):
            cols.append(f"ddq_ref{j}")
        f.write(",".join(cols) + "\n")
        
        # data
        for i in range(n_rows):
            t_val = t_data[0][i] if len(t_shape) == 1 else t_data[i][0]
            row = [f"{t_val:.6f}"]
            for j in range(7):
                row.append(f"{q_data[i][j]:.8f}")
            for j in range(7):
                row.append(f"{dq_data[i][j]:.8f}")
            for j in range(7):
                row.append(f"{ddq_data[i][j]:.8f}")
            f.write(",".join(row) + "\n")
    
    print(f"  ✅ {os.path.basename(npz_path)} -> {os.path.basename(csv_path)} ({n_rows} rows)")

def main():
    # 查找所有子文件夹下的 npz
    pattern = os.path.join(SCRIPT_DIR, "excitation_trajectories*", "traj_*.npz")
    npz_files = sorted(glob.glob(pattern))
    
    if not npz_files:
        print("未找到任何 .npz 轨迹文件!")
        return
    
    print(f"共找到 {len(npz_files)} 个轨迹文件，开始转换...\n")
    
    for npz_path in npz_files:
        parent = os.path.basename(os.path.dirname(npz_path))
        base = os.path.splitext(os.path.basename(npz_path))[0]
        csv_name = f"{parent}_{base}.csv"
        csv_path = os.path.join(os.path.dirname(npz_path), csv_name)
        convert_one(npz_path, csv_path)
    
    print(f"\n全部完成！共转换 {len(npz_files)} 个文件。")

if __name__ == "__main__":
    main()
