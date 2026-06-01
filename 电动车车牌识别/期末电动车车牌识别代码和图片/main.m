%% 图像预处理
clear all;
image=imread('images/D1.jpg');%A系列是正常图，B系列是明显倾斜，C系列是文字广告干扰，D系列是极端天气
figure(1),subplot(3,3,1),imshow(image);title('原图');
I1=rgb2gray(image);
figure(1),subplot(3,3,2),imshow(I1);title('灰度图');
figure(1),subplot(3,3,3),imhist(I1);title('灰度图直方图');
I2=edge(I1,'sobel',0.17,'both');
figure(1),subplot(3,3,4),imshow(I2);title('算子边缘检测');
se=[1;1;1];
I3=imerode(I2,se);
figure(1),subplot(3,3,5),imshow(I3);title('腐蚀后图像');
se=strel('rectangle',[20,20]);
I4=imclose(I3,se);
figure(1),subplot(3,3,6),imshow(I4);title('闭运算后');
I5=bwareaopen(I4,500);
figure(1),subplot(3,3,7),imshow(I5);title('从对象中移除小对象');
se = strel('rectangle',[50 80]);
I6 = imdilate(I5,se);
figure(1),subplot(3,3,8);imshow(I6);title('膨胀处理');
%%

%% 定位车牌
%% 定位车牌 (双模式：标准模式 + 倾斜增强模式)

% 初始化状态变量
plate_found = false; 
X0 = []; Y0 = []; X1 = []; Y1 = [];

% ---------------------------------------------------------
% 模式 1：尝试使用原始逻辑 (针对标准、正对的车牌)
% ---------------------------------------------------------
ed = edge(I6);
L = bwlabel(I6); % 标记连通域
L1 = bwlabel(ed);

% 遍历所有连通域
for i = 1:max(L(:))
    [y, x] = find(L == i);
    if isempty(x) || isempty(y), continue; end
    
    x0 = min(x(:));
    x1 = max(x(:));
    y0 = min(y(:));
    y1 = max(y(:));
    
    % 计算外接矩形宽高比
    width = x1 - x0;
    height = y1 - y0;
    
    % 保护：防止分母为0
    if height == 0, continue; end
    
    bl = width / height;
    
    % 原代码的筛选条件 (标准车牌比例)
    % 增加面积判断，防止切到很小的噪点
    area = length(x); 
    if bl > 1.8 && bl < 3.0 && area > 1000 
        X0 = x0;
        X1 = x1;
        Y0 = y0;
        Y1 = y1;
        plate_found = true;
        % 这里不break，是为了找到最后一个符合条件的(通常是最大的)，保持原逻辑习惯
    end
end

% ---------------------------------------------------------
% 模式判断与执行
% ---------------------------------------------------------

if plate_found
    % === 情况 A：标准模式成功 ===
    disp('模式1：检测到标准车牌，使用矩形裁剪...');
    I7 = imcrop(image, [X0, Y0, X1-X0, Y1-Y0]);
    figure(1), subplot(3,3,9); imshow(I7); title('裁剪后图像(标准)');
    
    % 这里的 I7 可能是歪的，稍后会由通用的“倾斜矫正”模块处理
    % 或者如果原图本来就不歪，下面的通用逻辑也能跑通
    
else
    % === 情况 B：标准模式失败，启动倾斜增强模式 ===
    disp('模式1失败 (车牌可能倾斜)，启动模式2：基于角度特征的定位...');
    
    % 使用 regionprops 获取更详细属性
    stats = regionprops(I6, 'Area', 'BoundingBox', 'MajorAxisLength', 'MinorAxisLength', 'Orientation', 'Image');
    
    best_idx = [];
    max_score = 0;
    
    for i = 1:length(stats)
        % 固有长宽比 (不受旋转影响)
        if stats(i).MinorAxisLength > 0
            ratio = stats(i).MajorAxisLength / stats(i).MinorAxisLength;
        else
            ratio = 0;
        end
        
        area = stats(i).Area;
        
        % 宽松的筛选条件 (电动车牌固有比例通常在 2.0-3.0)
        if ratio > 1.5 && ratio < 5.0 && area > 500
            % 简单的评分机制：面积越大越像车牌
            if area > max_score
                max_score = area;
                best_idx = i;
            end
        end
    end
    
    if ~isempty(best_idx)
        % 1. 宽松裁剪
        bb = stats(best_idx).BoundingBox;
        padding = 30; % 多切一点背景，防止旋转出界
        rect = [bb(1)-padding, bb(2)-padding, bb(3)+2*padding, bb(4)+2*padding];
        I_loose = imcrop(image, rect);
        
        % 2. 获取角度并旋转
        tilt_angle = stats(best_idx).Orientation;
        
        % 修正角度逻辑：regionprops 水平是0度，竖直是90度
        % 车牌如果是水平的，角度接近0或180；如果是歪的，就是那个角度
        if abs(tilt_angle) > 80 
             rot_angle = 0; % 保护：防止把竖着的东西当车牌转
        else
             rot_angle = -tilt_angle; % 负号是因为坐标系定义不同
        end
        
        disp(['检测到倾斜角度: ', num2str(tilt_angle), '°，正在预旋转...']);
        I7 = imrotate(I_loose, rot_angle, 'bilinear', 'crop'); % 这里的 I7 是已经转正的图
        
        figure(1), subplot(3,3,9); imshow(I7); title('裁剪并预旋转(增强模式)');
        
    else
        % 实在找不到了，防止报错，返回原图或者中间位置
        disp('错误：未找到任何疑似车牌区域，使用原图中心...');
        sz = size(image);
        I7 = imcrop(image, [sz(2)/4, sz(1)/4, sz(2)/2, sz(1)/3.8]); 
    end
end

%% 通用精修：根据白色像素点精切车牌 (兼容上述两种模式的结果)
% 无论是模式1还是模式2，最后都得到了 I7 (待精修的车牌区域)
% 下面的代码负责把多余的黑色背景或杂边切掉

[x, y, z] = size(I7);

% --- Y方向 (找上下边界) ---
White_y = zeros(y, 1);
for j = 1:y
    % 统计每一列的白色像素 (RGB > 200)
    % 注意：如果模式2旋转后有黑色背景(0,0,0)，这里会自动忽略，非常完美
    cols_vals = I7(:, j, :); 
    mask = (cols_vals(:,:,1)>180 & cols_vals(:,:,2)>180 & cols_vals(:,:,3)>180);
    White_y(j) = sum(mask);
end

% 简单的去噪逻辑
PY1 = 1;
while (PY1 < y && White_y(PY1) < 3) % 阈值设小一点，防止切过头
    PY1 = PY1 + 1;
end
PY2 = y;
while (PY2 > PY1 && White_y(PY2) < 3)
    PY2 = PY2 - 1;
end

% --- X方向 (找左右/上下边界，原代码这里的逻辑其实是找高度范围) ---
% 原代码逻辑：X是行(高)，Y是列(宽)
White_x = zeros(1, x);
for i = 1:x
    row_vals = I7(i, :, :);
    mask = (row_vals(:,:,1)>180 & row_vals(:,:,2)>180 & row_vals(:,:,3)>180);
    White_x(i) = sum(mask);
end

PX1 = 1;
while (PX1 < x && White_x(PX1) < 5) 
    PX1 = PX1 + 1;
end
PX2 = x;
while (PX2 > PX1 && White_x(PX2) < 5)
    PX2 = PX2 - 1;
end

% 裁剪
if PX2 > PX1 && PY2 > PY1
    I8 = I7(PX1:PX2, PY1:PY2, :);
else
    disp('精细裁剪失败，保持原 I7');
    I8 = I7;
end

figure(2); imshow(I8); title('定位剪切后的白色车牌图像');

%% 倾斜矫正 (Radon 变换 - 二次校准)
% 如果是模式2，I8已经是比较正的了，这里的Radon变换会检测出角度接近0，相当于微调
% 如果是模式1（原图就是歪的），这里负责把它转正

I9 = rgb2gray(I8);
I10 = edge(I9, 'sobel', 'vertical'); % 建议加上 'vertical' 增强垂直边缘检测

theta = -30:30; % 优化：只检测 -30 到 30 度，提高速度且防止误判为90度
[R, xp] = radon(I10, theta);
[~, J] = find(R == max(R(:))); % 找峰值
tilt_correction = theta(J); % 获取角度

% 只有当角度明显不为0时才旋转 (防止微小抖动造成的模糊)
if abs(tilt_correction) > 2
    disp(['执行 Radon 二次矫正，角度: ', num2str(tilt_correction)]);
    I11 = imrotate(I8, -tilt_correction, 'bilinear', 'crop');
    
    % 旋转二值图
    thresh = graythresh(I9);
    I12 = im2bw(I9, thresh);
    I13 = imrotate(I12, -tilt_correction, 'bilinear', 'crop');
else
    disp('角度正常，无需二次矫正');
    I11 = I8;
    thresh = graythresh(I9);
    I13 = im2bw(I9, thresh); % 你的代码后续用的是 I13
end

figure(4), subplot(1,2,1); imshow(I8); title('精切后原图');
figure(4), subplot(1,2,2); imshow(I11); title('最终矫正后');
figure(5), subplot(1,1,1); imshow(I13); title('最终二值化供分割');

%% 双轮电动车车牌字符切割 - 特殊布局版 (修复优化版)
% 车牌布局：汉字（城市名称）在顶部居中，字母数字在中部偏下
% 背景为白色，文字为黑色（I13应该是二值图像，字符为黑色，背景为白色）

[x,y]=size(I13);

% 首先，需要将图像反转，使字符为白色，背景为黑色，便于处理
% 如果当前是白底黑字，则反转
if mean(I13(:)) > 0.5  % 如果白色像素多于黑色像素
    I13 = ~I13;  % 反转图像，使字符为白色，背景为黑色
    disp('已反转图像：字符为白色，背景为黑色');
end

% 显示反转后的图像（确认正确）
figure(11), imshow(I13), title('反转后图像（字符为白，背景为黑）');

%% 步骤1：分离汉字区域和字母数字区域 (修改版：强制比例分割)
% 统计图像尺寸
[rows, cols] = size(I13);

% 显示水平投影 (仅作展示用，不再用于计算)
horizontal_proj = sum(I13, 2);
figure(12), 
subplot(1,2,1), plot(horizontal_proj, 1:rows), axis ij, title('水平投影(仅参考)');
ylabel('行号'), xlabel('白色像素数');

% --- [修改处：直接使用比例分割] ---
% 双层车牌经验值：汉字在顶部，大约占总高度的 35% - 40%
% 我们取 0.42) 作为分界线，这通常能完美避开两行之间的粘连
split_ratio = 0.42; 
split_line = round(rows * split_ratio);

disp(['使用固定比例分割，分割线位于第 ', num2str(split_line), ' 行']);

% 绘制分割线示意图
hold on;
plot([0 max(horizontal_proj)], [split_line split_line], 'r--', 'LineWidth', 2);
% -------------------------------

% 创建汉字区域和字母数字区域掩模
chinese_region = false(size(I13));
alnum_region = false(size(I13));

% 汉字区域：顶部到分割线
chinese_region(1:split_line, :) = true;

% 字母数字区域：分割线到底部
alnum_region(split_line:end, :) = true;

% 提取两个区域
chinese_area = I13 & chinese_region;
alnum_area = I13 & alnum_region;

% 显示分离结果
figure(12), subplot(1,2,2), 
imshow(chinese_area + 0.5*alnum_area), title('按比例强制分割结果');
hold on;
plot([1 cols], [split_line split_line], 'r--', 'LineWidth', 2);
legend('分割线');
%% 步骤2：切割汉字字符（单个汉字，位于顶部居中）
% 对汉字区域进行垂直投影
chinese_vertical_proj = sum(chinese_area, 1);

% 寻找汉字字符的左右边界
% 由于汉字是单个且居中，找到投影值大于阈值的连续区域
chinese_threshold = max(chinese_vertical_proj) * 0.3;
chinese_mask = chinese_vertical_proj > chinese_threshold;

% 找到连续区域的起始和结束
chinese_start = find(chinese_mask, 1, 'first');
chinese_end = find(chinese_mask, 1, 'last');

% 如果找到汉字区域
if ~isempty(chinese_start) && ~isempty(chinese_end)
    % 扩展一些边界，确保完整
    chinese_start = max(1, chinese_start - 2);
    chinese_end = min(y, chinese_end + 2);
    
    % 提取汉字字符
    I_Chinese = I13(1:split_line, chinese_start:chinese_end);
else
    % 如果没找到，使用整个汉字区域
    I_Chinese = chinese_area;
    disp('警告：未找到明显汉字字符，使用整个汉字区域');
end

%% 步骤3：切割字母数字字符（6个字符，位于中部偏下）

% --- [关键修改]：去除左右边缘噪声 ---
[h_region, w_region] = size(alnum_area);
ignore_margin = round(w_region * 0.05); % 忽略左右5%的区域（通常是车牌框）
alnum_area_clean = alnum_area;
alnum_area_clean(:, 1:ignore_margin) = 0; 
alnum_area_clean(:, end-ignore_margin:end) = 0;

% 对处理后的字母数字区域进行垂直投影
alnum_vertical_proj = sum(alnum_area_clean, 1);

% 显示字母数字区域的垂直投影
figure(13), 
subplot(2,1,1), plot(alnum_vertical_proj), title('字母数字区域垂直投影(已去边框)');
xlabel('列'), ylabel('白色像素数');

% 寻找字符区域（投影值大于阈值的区域）
alnum_threshold = max(alnum_vertical_proj) * 0.2;
alnum_mask = alnum_vertical_proj > alnum_threshold;

% 找到所有连续字符区域
[alnum_starts, alnum_ends] = find_continuous_regions(alnum_mask);

% --- [关键修改]：筛选逻辑优化 ---
% 1. 初步筛选：过滤掉宽度不合理的区域（太窄的噪点或太宽的粘连块）
valid_indices = [];
for k = 1:length(alnum_starts)
    w = alnum_ends(k) - alnum_starts(k);
    % 宽度阈值：大于3像素，且小于总宽度的1/4（防止误选大块噪声）
    if w > 3 && w < (w_region / 4)
        valid_indices = [valid_indices, k];
    end
end
alnum_starts = alnum_starts(valid_indices);
alnum_ends = alnum_ends(valid_indices);

% 检查筛选后的区域数量
if length(alnum_starts) >= 6
    % 如果区域多于6个，优先选择靠近图像中心的区域（字符通常居中，噪声在边缘）
    if length(alnum_starts) > 6
        % 计算每个区域的中心点
        centers = (alnum_starts + alnum_ends) / 2;
        img_center = w_region / 2;
        
        % 计算距离图像中心的距离
        distances = abs(centers - img_center);
        
        % 按距离排序，取最近的6个
        [~, dist_idx] = sort(distances, 'ascend');
        keep_idx = dist_idx(1:6);
        
        % 重新按位置排序（从左到右）
        keep_idx = sort(keep_idx);
        alnum_starts = alnum_starts(keep_idx);
        alnum_ends = alnum_ends(keep_idx);
    end
    
    % 如果正好是6个，直接使用，不需要额外操作
    
elseif length(alnum_starts) < 6
    disp('警告：连通域少于6个，切换至【强制整体均分法】');
    
    % 1. 找到整个包含文字的区域范围（忽略左边和右边的纯黑区域）
    % 利用垂直投影找到第一个和最后一个非零点
    total_proj = sum(alnum_area_clean, 1);
    
    % 这里的 2 是为了过滤掉只有1-2个像素宽的极细噪点
    valid_cols = find(total_proj > 2); 
    
    if isempty(valid_cols)
        % 如果实在找不到，就用全图
        real_start = 1; 
        real_end = w_region;
    else
        real_start = valid_cols(1);
        real_end = valid_cols(end);
    end
    
    % 2. 计算字符总宽度
    total_width = real_end - real_start + 1;
    
    % 3. 强制均分成 6 份
    char_w = floor(total_width / 6);
    
    % 4. 重新生成 6 个切割坐标
    alnum_starts = zeros(1, 6);
    alnum_ends = zeros(1, 6);
    
    for k = 1:6
        % 起始点
        s_pos = real_start + (k-1) * char_w;
        % 结束点
        e_pos = s_pos + char_w - 1;
        
        % 存入数组
        alnum_starts(k) = round(s_pos);
        alnum_ends(k)   = round(e_pos);
    end
    
    % 修正最后一个点的结束位置，确保不丢掉最右边的像素
    alnum_ends(6) = max(alnum_ends(6), real_end);
    
    disp(['强制均分完成，总宽：', num2str(total_width), '，单字宽约：', num2str(char_w)]);
end

% 确保有6个字符区域
if length(alnum_starts) < 6
    % 补全到6个
    while length(alnum_starts) < 6
        alnum_starts = [alnum_starts, alnum_starts(end)+10];
        alnum_ends = [alnum_ends, alnum_ends(end)+10];
    end
    alnum_starts = alnum_starts(1:6);
    alnum_ends = alnum_ends(1:6);
end

% 提取6个字母数字字符
I_Alnum = cell(1,6);
for i = 1:6
    % 调整边界，确保不超出图像范围
    start_col = max(1, alnum_starts(i) - 1);
    end_col = min(y, alnum_ends(i) + 1);
    
    % 提取字符
    I_Alnum{i} = I13(split_line:end, start_col:end_col);
end

%% 步骤4：显示切割结果
% 显示汉字字符
figure(14), 
subplot(3,3,1), imshow(I13), title('原车牌图像');
subplot(3,3,2), imshow(I_Chinese), title('汉字字符');

% 显示字母数字字符
for i = 1:6
    subplot(3,3,i+2), imshow(I_Alnum{i}), title(['字母数字', num2str(i)]);
end

%% 步骤5：归一化处理
% 汉字字符归一化
norm_height = 40;
norm_width = 40;  % 汉字通常更宽

I_Chinese_norm = imresize(I_Chinese, [norm_height, norm_width]);

%% 修复后的步骤5：归一化处理（保持比例 + 居中填充）

% 定义标准尺寸
target_height = 40;
target_width = 20;

I_Alnum_norm = cell(1,6);

for i = 1:6
    % 1. 获取原始切割出来的字符
    temp_char = I_Alnum{i};
    
    % --- 可选：切除底部干扰 (保留之前的逻辑) ---
    [h_temp, w_temp] = size(temp_char);
    if h_temp > 5 % 确保图像高度足够，防止报错
    % 去掉上面10%和下面20%，保留中间70%
    start_row = round(h_temp * 0.04);  % 从10%处开始
    end_row = round(h_temp * 0.77);    % 到80%处结束（即去掉下面20%）
    temp_char = temp_char(start_row:end_row, :);
end
    
    % 2. 【核心修改】保持长宽比缩放
    % 先把高度缩放到 target_height (40)
    [r, c] = size(temp_char);
    scale = target_height / r;
    temp_resized = imresize(temp_char, scale);
    
    % 获取缩放后的新尺寸
    [r_new, c_new] = size(temp_resized);
    
    % 3. 创建一个全黑的背景容器 [40, 20]
    norm_img = zeros(target_height, target_width);
    
    % 4. 将缩放后的字符“居中”放入容器
    if c_new <= target_width
        % 如果宽度小于20，计算起始列，使其居中
        start_col = floor((target_width - c_new) / 2) + 1;
        % 将图像填入
        norm_img(1:target_height, start_col : start_col + c_new - 1) = temp_resized;
    else
        % 特殊情况：如果原图本身就特别宽（极其少见），则只能强制压缩到20宽
        norm_img = imresize(temp_resized, [target_height, target_width]);
    end
    
    % 5. 确保是二值图像 (imresize插值后可能会变成灰度小数)
    I_Alnum_norm{i} = im2bw(norm_img, 0.5); 
end

%% 步骤6：显示归一化结果
figure(15),
subplot(2,4,1), imshow(I_Chinese_norm), title('汉字（归一化）');

for i = 1:6
    subplot(2,4,i+1), imshow(I_Alnum_norm{i}), title(['字符', num2str(i)]);
end

%% 步骤7：字符精炼处理
% 汉字字符精炼
I_Chinese_final = bwareaopen(I_Chinese_norm, 20);
I_Chinese_final = imfill(I_Chinese_final, 'holes');

% 字母数字字符精炼
for i = 1:6
    I_Alnum_norm{i} = bwareaopen(I_Alnum_norm{i}, 10);

end

%% 步骤8：保存结果
% 保存所有字符图像
save('electric_plate_chars.mat', 'I_Chinese_final', 'I_Alnum_norm');

disp('字符切割完成！');
disp(['汉字字符大小：', num2str(size(I_Chinese_final))]);
for i = 1:6
    disp(['字母数字字符', num2str(i), '大小：', num2str(size(I_Alnum_norm{i}))]);
end

%% 辅助函数：查找连续区域
function [starts, ends] = find_continuous_regions(mask)
    % 找到掩模中连续为true的区域
    starts = [];
    ends = [];
    
    in_region = false;
    start_idx = 1;
    
    for i = 1:length(mask)
        if mask(i) && ~in_region
            % 进入新区域
            in_region = true;
            start_idx = i;
        elseif ~mask(i) && in_region
            % 离开区域
            in_region = false;
            ends = [ends, i-1];
            starts = [starts, start_idx];
        end
    end
    
    % 处理最后一个区域
    if in_region
        ends = [ends, length(mask)];
        starts = [starts, start_idx];
    end
    
    % 过滤掉太小的区域（可能是噪声）
    min_width = 3;
    widths = ends - starts + 1;
    valid = widths >= min_width;
    starts = starts(valid);
    ends = ends(valid);
end

% 1. 加载切割好的字符数据
if exist('electric_plate_chars.mat', 'file')
    load('electric_plate_chars.mat');
else
    error('未找到字符数据文件 electric_plate_chars.mat，请先运行分割代码。');
end

%% 2. 准备模板库 (多模板升级版)
% 核心思想：不再是一对一，而是把所有模板都加载进一个大列表，记录它们代表谁
% -------------------------------------------------------------------
template_path = 'templates/'; 
file_ext = '.jpg'; % 你的模板格式

% 定义我们关心的字符范围 (用于过滤无关文件)
valid_chars = ['0':'9', 'A':'Z']; 

% 准备两个列表（容器）
% library_imgs: 存图片数据的 cell 数组
% library_labels: 存对应的字符标签 ('0', 'A' 等)
library_imgs = {};   
library_labels = []; 

disp('正在加载多重模板库...');

% 设定标准大小 (必须与切割代码一致)
std_height = 40;
std_width = 20;

% 遍历标准字符集，去文件夹里找所有匹配的文件
for k = 1:length(valid_chars)
    target_char = valid_chars(k);
    
    % 查找所有以该字符开头的文件 (例如找 'A*.jpg')
    % 这样 'A.jpg', 'A_1.jpg', 'A_bold.jpg' 都会被找到
    files = dir(fullfile(template_path, [target_char, '*', file_ext]));
    
    for f = 1:length(files)
        fname = fullfile(template_path, files(f).name);
        
        try
            % 读取并预处理
            tmp_img = imread(fname);
            
            if size(tmp_img, 3) == 3
                tmp_img = rgb2gray(tmp_img);
            end
            
            % 二值化
            level = graythresh(tmp_img);
            tmp_img = im2bw(tmp_img, level);
            
            % 确保白字黑底
            if sum(tmp_img(1,:)) + sum(tmp_img(end,:)) > size(tmp_img,2)
                 tmp_img = ~tmp_img; 
            end
            
            % 归一化
            tmp_img = imresize(tmp_img, [std_height, std_width]);
            
            % 存入库中
            % 这里的 end+1 意思是往列表末尾追加
            library_imgs{end+1} = tmp_img;
            library_labels(end+1) = target_char; % 记录这张图代表 'target_char'
            
        catch
            warning(['跳过损坏文件: ', fname]);
        end
    end
end

disp(['模板加载完成！共加载了 ', num2str(length(library_imgs)), ' 个模板样本。']);

%% 3. 字符识别 (多模板匹配版)
result_string = ''; 
confidence_scores = zeros(1, 6); 

disp('开始识别字符 (Multi-Template Matching)...');

figure(20);
sgtitle('字符识别结果展示');

for i = 1:6
    % 获取待识别字符图像
    current_char = I_Alnum_norm{i};
    
    % 确保输入也是二值化且大小一致
    current_char = imresize(current_char, [std_height, std_width]);
    
    max_corr = -1;       % 当前最高的相似度
    best_char = '?';     % 暂时认为的最佳字符
    best_tmpl_img = [];  % 记录匹配到的那张最佳模板图（用于显示）
    
    % === 核心变化：遍历整个大库，而不是只遍历字符集 ===
    for k = 1:length(library_imgs)
        tmpl = library_imgs{k};
        tmpl_label = library_labels(k);
        
        % 计算相似度
        r = corr2(double(current_char), double(tmpl));
        
        % 如果这张模板的分数比之前的都高，它就是新的冠军
        if r > max_corr
            max_corr = r;
            best_char = tmpl_label;
            best_tmpl_img = tmpl;
        end
    end
    
    % 记录结果
    result_string = [result_string, best_char];
    confidence_scores(i) = max_corr;
    
    % 显示过程
    subplot(2, 6, i);
    
    % 为了直观，把“原图”和“匹配到的最佳模板”拼在一起显示
    if ~isempty(best_tmpl_img)
        combined_show = [current_char, best_tmpl_img]; 
        imshow(combined_show);
        title(['识别: ', best_char]);
        xlabel(['相似度: ', num2str(max_corr, '%.2f')]);
    else
        imshow(current_char);
        title('识别失败');
    end
end

%% 4. 输出最终结果
% 处理汉字（此处仅做占位，因为汉字模板匹配需要单独一套庞大的模板库）
% 简单假设汉字是 "广" 或其他，这里不做识别，直接输出空或占位符
chinese_result = '未识别'; 

disp('--------------------------------');
disp('识别处理结束');
disp(['识别到的车牌号码: ', result_string]);
disp('--------------------------------');



% 在图形窗口显示最终大结果
figure(21);
text_str = ['识别结果: ', result_string];
axis off;
text(0.1, 0.5, text_str, 'FontSize', 30, 'FontWeight', 'bold', 'Color', 'blue');
title('最终输出');