import pandas as pd

# 读取 Parquet 文件
parquet_path = "/home/hhjiang/.cache/huggingface/hub/datasets--danaaubakirova--koch_test/snapshots/384c413b9c738408b5890ae1adeddca1cc1aed3e/data/chunk-000/episode_000041.parquet"
df = pd.read_parquet(parquet_path)

# 查看数据框的结构
print("DataFrame columns:", df.columns.tolist())
print("First few rows:")
print(df.head())

# 检查是否有图像数据列
if 'image' in df.columns or 'frame' in df.columns:
    sample_data = df.iloc[0]['image']  # 或 'frame'，取决于实际列名
    print("Type of image data:", type(sample_data))
    print("Sample data shape or length:", sample_data.shape if hasattr(sample_data, 'shape') else len(sample_data))