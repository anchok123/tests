function missile_intercept()
    % Очистка окружения
    clear; clc; close all;

    % --- ПАРАМЕТРЫ МОДЕЛИ ---

    % ВРЕМЯ
    dt = 0.05;          % Шаг времени (сек) - достаточно мал для плавности
    max_time = 30;      % Максимальное время симуляции

    % ЦЕЛЬ (Вражеская ракета)
    tgt_pos = [0, 500];      % Старт: x=0, высота=500м
    tgt_vel = [250, 250];    % Начальная скорость: летит вправо-вверх (м/с)
    g = 9.81;                % Гравитация (м/с^2) для цели

    % ПЕРЕХВАТЧИК (ПВО)
    int_pos = [8000, 0];     % Старт: справа (x=8000), с земли (y=0)
    int_speed = 450;         % Скорость перехватчика (м/с) - быстрее цели
    % Начальный вектор скорости перехватчика (направлен влево-вверх)
    launch_angle = 135 * (pi/180);
    int_vel = [int_speed * cos(launch_angle), int_speed * sin(launch_angle)];

    % НАВИГАЦИЯ (Proportional Navigation)
    N = 4;                   % Навигационная константа (обычно 3-5)
    max_g_load = 20;         % Ограничение перегрузки (в g)

    % УСЛОВИЕ ПЕРЕХВАТА
    kill_radius = 20;        % Радиус поражения (м)

    % --- ГРАФИКА ---
    figure('Color', 'w', 'Name', 'Missile Intercept Simulation', 'NumberTitle', 'off');
    hold on; grid on; axis equal;

    % Настройка осей (примерная, будет авто-масштабироваться, но зададим лимиты для старта)
    axis([-500 8500 0 4000]);
    xlabel('Дистанция (м)'); ylabel('Высота (м)');
    title('Симуляция перехвата: Пропорциональная навигация');

    % Создание графических объектов
    h_tgt_trail = plot(nan, nan, 'Color', 'r', 'LineWidth', 1.5);
    h_int_trail = plot(nan, nan, 'Color', 'b', 'LineWidth', 1.5);
    h_tgt_body  = plot(0, 0, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 6);
    h_int_body  = plot(0, 0, 'b^', 'MarkerFaceColor', 'b', 'MarkerSize', 6);

    % Легенда
    legend([h_tgt_body, h_int_body], {'Цель', 'Перехватчик'}, 'Location', 'NorthWest');

    % --- ГЛАВНЫЙ ЦИКЛ ---
    is_intercepted = false;
    hit_ground = false;

    % Хранение истории позиций
    tgt_hist_x = []; tgt_hist_y = [];
    int_hist_x = []; int_hist_y = [];

    for t = 0:dt:max_time
        % 1. Расчет физики ЦЕЛИ (Баллистика)
        % x = x + vx*dt, y = y + vy*dt - 0.5*g*dt^2 (Эйлер)
        tgt_pos = tgt_pos + tgt_vel * dt;
        tgt_vel(2) = tgt_vel(2) - g * dt; % Гравитация влияет на вертикальную скорость

        % 2. Расчет физики ПЕРЕХВАТЧИКА (PN Guidance)

        % Вектор дальности (от перехватчика к цели)
        R_vec = tgt_pos - int_pos;
        dist = norm(R_vec);

        % Вектор относительной скорости (Цель - Перехватчик)
        V_rel = tgt_vel - int_vel;

        % Скорость сближения (Closing Velocity)
        % Проекция V_rel на линию визирования
        V_closing = -(dot(R_vec, V_rel) / dist);

        % Если мы удаляемся, симуляцию можно остановить (промах)
        if V_closing < 0 && dist > 500
             text(mean([tgt_pos(1), int_pos(1)]), mean([tgt_pos(2), int_pos(2)]), ...
                 'ПРОМАХ (Цель уходит)', 'Color', 'k', 'FontSize', 12, 'HorizontalAlignment', 'center');
             break;
        end

        % Угловая скорость линии визирования (Line of Sight Rate - Omega)
        % Omega = (Rx * Vy - Ry * Vx) / R^2 (2D Cross product / R^2)
        % Это скорость вращения вектора дальности
        omega = (R_vec(1) * V_rel(2) - R_vec(2) * V_rel(1)) / (dist^2);

        % Расчет желаемого поперечного ускорения (Команда PN)
        % a_cmd = N * V_closing * omega
        a_lateral_mag = N * V_closing * omega;

        % Ограничение перегрузки (реализм)
        limit_acc = max_g_load * 9.81;
        if abs(a_lateral_mag) > limit_acc
            a_lateral_mag = sign(a_lateral_mag) * limit_acc;
        end

        % Применение ускорения
        % Ускорение должно быть перпендикулярно вектору скорости перехватчика
        % Вектор скорости перехватчика:
        v_int_mag = norm(int_vel);

        if v_int_mag > 0
            % Единичный вектор скорости
            u_vel = int_vel / v_int_mag;
            % Вектор, перпендикулярный скорости (-y, x) для поворота влево
            u_perp = [-u_vel(2), u_vel(1)];

            % Вектор ускорения
            a_vec = u_perp * a_lateral_mag;

            % Обновление скорости перехватчика
            int_vel = int_vel + a_vec * dt;

            % Нормализация скорости (если считаем, что двигатель поддерживает конст. скорость)
            % Или можно добавить легкое сопротивление. Оставим постоянной для красоты траектории.
            int_vel = (int_vel / norm(int_vel)) * int_speed;
        end

        % Обновление позиции перехватчика
        int_pos = int_pos + int_vel * dt;

        % 3. Проверка столкновения
        if dist < kill_radius
            is_intercepted = true;
            plot(tgt_pos(1), tgt_pos(2), 'kp', 'MarkerSize', 15, 'MarkerFaceColor', 'y');
            text(tgt_pos(1), tgt_pos(2)+200, sprintf('ПЕРЕХВАТ!\nT=%.2fc', t), ...
                'HorizontalAlignment', 'center', 'FontWeight', 'bold');
            break;
        end

        % 4. Проверка удара о землю
        if tgt_pos(2) < 0 || int_pos(2) < 0
            hit_ground = true;
            break;
        end

        % 5. Отрисовка
        tgt_hist_x = [tgt_hist_x, tgt_pos(1)];
        tgt_hist_y = [tgt_hist_y, tgt_pos(2)];
        int_hist_x = [int_hist_x, int_pos(1)];
        int_hist_y = [int_hist_y, int_pos(2)];

        set(h_tgt_trail, 'XData', tgt_hist_x, 'YData', tgt_hist_y);
        set(h_int_trail, 'XData', int_hist_x, 'YData', int_hist_y);

        set(h_tgt_body, 'XData', tgt_pos(1), 'YData', tgt_pos(2));
        set(h_int_body, 'XData', int_pos(1), 'YData', int_pos(2));

        % Динамическое обновление заголовка
        title(sprintf('Time: %.2f s | Dist: %.1f m | G-load: %.1f g', ...
              t, dist, abs(a_lateral_mag)/9.81));

        drawnow; % Отрисовка

        % Небольшая пауза для "кинематографичности", если компьютер слишком быстрый
        % pause(0.01);
    end

    if ~is_intercepted && ~hit_ground
         text(tgt_pos(1), tgt_pos(2), 'ВРЕМЯ ИСТЕКЛО', 'HorizontalAlignment', 'center');
    elseif hit_ground
         text(tgt_pos(1), tgt_pos(2), 'УДАР О ЗЕМЛЮ', 'HorizontalAlignment', 'center');
    end

    hold off;
end
