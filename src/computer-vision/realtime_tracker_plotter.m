% =========================================================================
% realtime_tracker_plotter.m
% 3D Real-time Visualization Suite for Python-UDP Object Tracking
% =========================================================================

function realtime_tracker_plotter()
    % ---------------------------------------------------------------------
    % پاکسازی اولیه محیط و توقف تایمرهای قبلی (با بررسی خالی نبودن)
    % ---------------------------------------------------------------------
    existingTimers = timerfindall;
    if ~isempty(existingTimers)
        stop(existingTimers);
        delete(existingTimers);
    end
    close all force;
    clc;

    % ---------------------------------------------------------------------
    % 1. تنظیمات شبکه UDP
    % ---------------------------------------------------------------------
    udpPort = 5005;
    try
        u = udpport('LocalPort', udpPort, 'Timeout', 1);
        disp(['[INFO] Listening on UDP Port: ', num2str(udpPort)]);
    catch
        error('[ERROR] Could not open UDP port. Is it already in use?');
    end

    % ---------------------------------------------------------------------
    % 2. تنظیمات و متغیرهای داده‌ای
    % ---------------------------------------------------------------------
    % محدودیت محورها (بر اساس فضای پایتون تنظیم کنید)
    limX = [-100, 100];
    limY = [-100, 100];
    limZ = [0, 200];

    % متغیرهای تاریخچه (بافر دایره‌ای)
    maxTrajPoints = 1000;
    xHistory = nan(1, maxTrajPoints);
    yHistory = nan(1, maxTrajPoints);
    zHistory = nan(1, maxTrajPoints);
    currIdx = 0;

    % متغیرهای هیت‌مپ
    gridSize = 10;
    xEdges = limX(1):gridSize:limX(2);
    yEdges = limY(1):gridSize:limY(2);
    zEdges = limZ(1):gridSize:limZ(2);
    heatmapGrid = zeros(length(xEdges)-1, length(yEdges)-1, length(zEdges)-1);

    % ---------------------------------------------------------------------
    % 3. آماده‌سازی پنجره‌های گرافیکی (Figures)
    % ---------------------------------------------------------------------
    % تابع بستن امن برای همه پنجره‌ها
    closeFcn = @(src, event) cleanupAndClose(u);

    % --- Figure 1: Current Position ---
    f1 = figure('Name', 'Figure 1: Current Position', 'NumberTitle', 'off', 'CloseRequestFcn', closeFcn);
    ax1 = axes(f1); hold(ax1, 'on'); grid(ax1, 'on'); view(ax1, 3);
    axis(ax1, [limX limY limZ]);
    xlabel('X'); ylabel('Y'); zlabel('Z');
    
    % رسم کف در Z=0
    [mx, my] = meshgrid(linspace(limX(1), limX(2), 20), linspace(limY(1), limY(2), 20));
    mz = zeros(size(mx));
    mesh(ax1, mx, my, mz, 'FaceColor', 'none', 'EdgeColor', [0.8 0.8 0.8]);
    
    % رسم محورهای ضخیم خاکستری تیره در X=0, Y=0, Z=0
    line(ax1, [0 0], limY, [0 0], 'Color', [0.3 0.3 0.3], 'LineWidth', 2);
    line(ax1, limX, [0 0], [0 0], 'Color', [0.3 0.3 0.3], 'LineWidth', 2);
    line(ax1, [0 0], [0 0], limZ, 'Color', [0.3 0.3 0.3], 'LineWidth', 2);
    
    % نشانگر موقعیت فعلی
    hCurrent = plot3(ax1, NaN, NaN, NaN, 'o', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'k');

    % --- Figure 2: Trajectory ---
    f2 = figure('Name', 'Figure 2: Trajectory', 'NumberTitle', 'off', 'CloseRequestFcn', closeFcn);
    ax2 = axes(f2); hold(ax2, 'on'); grid(ax2, 'on'); view(ax2, 3);
    axis(ax2, [limX limY limZ]);
    xlabel('X'); ylabel('Y'); zlabel('Z');
    
    % خط مسیر و نشانگر سر مسیر (قرمز بزرگتر)
    hTraj = plot3(ax2, NaN, NaN, NaN, 'b-', 'LineWidth', 1.5);
    hTrajHead = plot3(ax2, NaN, NaN, NaN, 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');

    % --- Figure 3: Heatmap ---
    f3 = figure('Name', 'Figure 3: Spatial Heatmap', 'NumberTitle', 'off', 'CloseRequestFcn', closeFcn);
    ax3 = axes(f3); hold(ax3, 'on'); grid(ax3, 'on'); view(ax3, 3);
    axis(ax3, [limX limY limZ]);
    xlabel('X'); ylabel('Y'); zlabel('Z');
    colormap(ax3, 'jet'); % نقشه رنگی از آبی به قرمز
    colorbar(ax3);
    
    % شیء اسکتر برای هیت‌مپ
    hHeat = scatter3(ax3, NaN, NaN, NaN, 50, NaN, 'filled', 'MarkerEdgeColor', 'k');

    % ---------------------------------------------------------------------
    % 4. تنظیمات تایمر برای دریافت بی‌درنگ
    % ---------------------------------------------------------------------
    t = timer('ExecutionMode', 'fixedRate', 'Period', 0.1, ...
              'TimerFcn', @updatePlots, 'ErrorFcn', @(~,~)disp('Timer Error'));
    start(t);
    disp('[INFO] System running. Start the Python sender.');

    % ---------------------------------------------------------------------
    % 5. تابع اصلی آپدیت گرافیک
    % ---------------------------------------------------------------------
    function updatePlots(~, ~)
        try
            if u.NumBytesAvailable > 0
                % --- تخلیه بافر برای از بین بردن لگ (فقط آخرین دیتا مهم است) ---
                while u.NumBytesAvailable > 0
                    dataStr = readline(u);
                end
                
                % استخراج X, Y, Z با استفاده از RegEx
                xToken = regexp(dataStr, 'X:(-?\d+\.?\d*)', 'tokens');
                yToken = regexp(dataStr, 'Y:(-?\d+\.?\d*)', 'tokens');
                zToken = regexp(dataStr, 'Z:(-?\d+\.?\d*)', 'tokens');
                
                if ~isempty(xToken) && ~isempty(yToken) && ~isempty(zToken)
                    xVal = str2double(xToken{1}{1});
                    yVal = str2double(yToken{1}{1});
                    zVal = str2double(zToken{1}{1});
                    
                    % 1. آپدیت Figure 1 (Current)
                    set(hCurrent, 'XData', xVal, 'YData', yVal, 'ZData', zVal);
                    
                    % 2. آپدیت Figure 2 (Trajectory)
                    currIdx = currIdx + 1;
                    idx = mod(currIdx - 1, maxTrajPoints) + 1;
                    xHistory(idx) = xVal;
                    yHistory(idx) = yVal;
                    zHistory(idx) = zVal;
                    
                    if currIdx > maxTrajPoints
                        plotX = [xHistory(idx+1:end), xHistory(1:idx)];
                        plotY = [yHistory(idx+1:end), yHistory(1:idx)];
                        plotZ = [zHistory(idx+1:end), zHistory(1:idx)];
                    else
                        plotX = xHistory(1:currIdx);
                        plotY = yHistory(1:currIdx);
                        plotZ = zHistory(1:currIdx);
                    end
                    set(hTraj, 'XData', plotX, 'YData', plotY, 'ZData', plotZ);
                    set(hTrajHead, 'XData', xVal, 'YData', yVal, 'ZData', zVal);
                    
                    % 3. آپدیت Figure 3 (Heatmap)
                    xBin = find(xVal >= xEdges(1:end-1) & xVal < xEdges(2:end), 1);
                    yBin = find(yVal >= yEdges(1:end-1) & yVal < yEdges(2:end), 1);
                    zBin = find(zVal >= zEdges(1:end-1) & zVal < zEdges(2:end), 1);
                    
                    if ~isempty(xBin) && ~isempty(yBin) && ~isempty(zBin)
                        heatmapGrid(xBin, yBin, zBin) = heatmapGrid(xBin, yBin, zBin) + 1;
                        [xInd, yInd, zInd] = ind2sub(size(heatmapGrid), find(heatmapGrid > 0));
                        xCenters = xEdges(xInd) + gridSize/2;
                        yCenters = yEdges(yInd) + gridSize/2;
                        zCenters = zEdges(zInd) + gridSize/2;
                        heatValues = heatmapGrid(heatmapGrid > 0);
                        
                        % بزرگتر شدن و تغییر رنگ نقاط پرتردد
                        set(hHeat, 'XData', xCenters, 'YData', yCenters, 'ZData', zCenters, ...
                            'CData', heatValues, 'SizeData', 50 + min(heatValues, 50)*2);
                    end
                    
                    % اعمال سریع تغییرات گرافیکی
                    drawnow limitrate;
                end
            end
        catch
            % جلوگیری از توقف برنامه در صورت فرمت اشتباه دیتا یا خطای تبدیل
        end
    end

    % ---------------------------------------------------------------------
    % 6. تابع خروج امن (Cleanup)
    % ---------------------------------------------------------------------
    function cleanupAndClose(udpObj)
        disp('[INFO] Shutting down tracker system...');
        try
            % اطمینان از بسته شدن تایمرها هنگام خروج
            tAll = timerfindall;
            if ~isempty(tAll)
                stop(tAll);
                delete(tAll);
            end
        catch
        end
        try
            delete(udpObj);
        catch
        end
        delete(findall(0, 'Type', 'figure')); % بستن تمام پنجره‌ها
        disp('[INFO] Clean exit successful.');
    end
end
