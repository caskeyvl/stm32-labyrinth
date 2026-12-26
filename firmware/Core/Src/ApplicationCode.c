/*
 * ApplicationCode.c
 *
 *  Created on: Nov 14, 2023
 *      Author: xcowa
 */

#include "ApplicationCode.h"
#include "SEGGER_RTT.h"
#include "SEGGER_SYSVIEW.h"

extern uint16_t frameBuffer[];

// Text helpers rotated 180° because the board is held with USB-up in play
// orientation, so the LCD's native (0,0) is the player's bottom-right.
static void DrawChar180(int userX, int userY, uint8_t ascii, uint16_t color) {
	ascii -= 32;
	const uint16_t W = Font16x24.Width;
	const uint16_t H = Font16x24.Height;
	const uint16_t *glyph = &Font16x24.table[ascii * H];
	int baseX = LCD_PIXEL_WIDTH  - userX - W;
	int baseY = LCD_PIXEL_HEIGHT - userY - H;
	for(int r = 0; r < H; r++) {
		uint16_t row = glyph[r];
		for(int col = 0; col < W; col++) {
			if(!(row & (0x1 << col))) continue;
			int px = baseX + (W - 1 - col);
			int py = baseY + (H - 1 - r);
			if(px >= 0 && px < LCD_PIXEL_WIDTH && py >= 0 && py < LCD_PIXEL_HEIGHT)
				frameBuffer[py * LCD_PIXEL_WIDTH + px] = color;
		}
	}
}

static void DrawString180(int userX, int userY, const char *s, uint16_t color) {
	int x = userX;
	while(*s) {
		DrawChar180(x, userY, (uint8_t)*s, color);
		x += 15;
		s++;
	}
}

static void DrawNumber180(int userX, int userY, uint32_t n, uint16_t color) {
	char buf[12];
	int i = 0;
	if(n == 0) { buf[i++] = '0'; }
	else {
		char tmp[12]; int t = 0;
		while(n > 0 && t < 11) { tmp[t++] = '0' + (n % 10); n /= 10; }
		while(t > 0) { buf[i++] = tmp[--t]; }
	}
	buf[i] = '\0';
	DrawString180(userX, userY, buf, color);
}

static void FastFillRect(int x, int y, int w, int h, uint16_t color) {
	if(x < 0) { w += x; x = 0; }
	if(y < 0) { h += y; y = 0; }
	if(x + w > LCD_PIXEL_WIDTH)  w = LCD_PIXEL_WIDTH  - x;
	if(y + h > LCD_PIXEL_HEIGHT) h = LCD_PIXEL_HEIGHT - y;
	if(w <= 0 || h <= 0) return;
	for(int yi = 0; yi < h; yi++) {
		uint16_t *p = &frameBuffer[(y + yi) * LCD_PIXEL_WIDTH + x];
		for(int xi = 0; xi < w; xi++) *p++ = color;
	}
}

// Mutex-protected shared state
static GyroData_t       boardAngle;
static DisruptorState_t disruptorState = { .disruptorActive = false, .energy_mJ = MAX_ENERGY };
static DroneState_t 	droneState;
static GameData_t       gameData = {
		.status = GAME_RUNNING,
		.elapsedMs = 0,
		.remainingMs = TIME_TO_COMPLETE_MS,
		.nextWaypointIdx = 1,  // drone starts at waypoint #0
		.scoreMs = 0
};

// MazePixelColor (per-pixel hot path) reads this; RenderTask is the only writer.
static volatile int currentTargetWaypoint = 1;

Maze_t maze;
const uint16_t waypoint_mm[NUM_WAYPOINTS][2] = {
		{50, 50}, {130, 50}, {130, 130}, {50, 130}
};

// Precomputed at boot so the per-pixel hot paths skip MM_TO_PX divisions.
static int wp_px[NUM_WAYPOINTS][2];
static int wp_radius_px;
static int wp_r2_outer, wp_r2_thk, wp_r2_thn;

// Task handles
static osThreadId_t gyroReaderTaskHandle;
static osThreadId_t disruptorTaskHandle;
static osThreadId_t physicsTaskHandle;
static osThreadId_t gameTaskHandle;
static osThreadId_t renderTaskHandle;
static osThreadId_t ledTaskHandle;

// Mutex handles
osMutexId_t  boardAngleMutex;
osMutexId_t  disruptorMutex;
osMutexId_t  physicsMutex;
osMutexId_t  gameDataMutex;

// Event flags
osEventFlagsId_t boardUpdateFlag;
osEventFlagsId_t physicsUpdateFlag;
osEventFlagsId_t gameUpdateFlag;

osSemaphoreId_t buttonSemaphore;

static void WaypointPrecompute(void) {
	for(int i = 0; i < NUM_WAYPOINTS; i++) {
		wp_px[i][0] = MM_TO_PX(waypoint_mm[i][0]);
		wp_px[i][1] = MM_TO_PX(waypoint_mm[i][1]);
	}
	wp_radius_px = MM_TO_PX(WAYPOINT_DIA_MM / 2);
	wp_r2_outer  = wp_radius_px * wp_radius_px;
	wp_r2_thk    = (wp_radius_px - 3) * (wp_radius_px - 3);
	wp_r2_thn    = (wp_radius_px - 1) * (wp_radius_px - 1);
}

void ApplicationInit(void)
{
	SEGGER_SYSVIEW_Conf();
	LTCD__Init();
	LTCD_Layer_Init(0);
    MazeGenerate();
    WaypointPrecompute();
    Gyro_Init();
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

void ApplicationInitTasks(void)
{
	// Gyro Reader Task Attr
	const osThreadAttr_t gyroReaderTask_attributes = {
			.name = "gyroReaderTask",
			.stack_size = 1024,
			.priority = (osPriority_t) osPriorityNormal,
	};

	// Disruptor Task Attr
	const osThreadAttr_t disruptorTask_attributes = {
			.name = "disruptorTask",
			.stack_size = 1024,
			.priority = (osPriority_t) osPriorityNormal,
	};

	// Physics Task Attr
	const osThreadAttr_t physicsTask_attributes = {
			.name = "physicsTask",
			.stack_size = 1024,
			.priority = (osPriority_t) osPriorityNormal,
	};

	// Game Task Attr
	const osThreadAttr_t gameTask_attributes = {
			.name = "gameTask",
			.stack_size = 1024,
			.priority = (osPriority_t) osPriorityNormal,
	};

	// Render Task Attr
	const osThreadAttr_t renderTask_attributes = {
			.name = "renderTask",
			.stack_size = 1024,
			.priority = (osPriority_t) osPriorityNormal,
	};

	// LED Task Attr — low priority so it only runs in the gaps between render/physics
	const osThreadAttr_t ledTask_attributes = {
			.name = "ledTask",
			.stack_size = 512,
			.priority = (osPriority_t) osPriorityBelowNormal,
	};

	// Init mutexes
	boardAngleMutex 	= osMutexNew(NULL);
	disruptorMutex  	= osMutexNew(NULL);
	physicsMutex    	= osMutexNew(NULL);
	gameDataMutex   	= osMutexNew(NULL);

	// Init flags
	boardUpdateFlag 	= osEventFlagsNew(NULL);
	physicsUpdateFlag 	= osEventFlagsNew(NULL);
	gameUpdateFlag  	= osEventFlagsNew(NULL);

	// Init semaphore
	buttonSemaphore = osSemaphoreNew(1, 0, NULL);

	// Init tasks
	gyroReaderTaskHandle = osThreadNew(GyroReaderTask, NULL, &gyroReaderTask_attributes);
	if(gyroReaderTaskHandle == NULL) while(1);
	disruptorTaskHandle  = osThreadNew(DisruptorTask, NULL, &disruptorTask_attributes);
	if(disruptorTaskHandle == NULL) while(1);
	physicsTaskHandle    = osThreadNew(PhysicsTask, NULL, &physicsTask_attributes);
	if(physicsTaskHandle == NULL) while(1);
	gameTaskHandle       = osThreadNew(GameTask, NULL, &gameTask_attributes);
	if(gameTaskHandle == NULL) while(1);
	renderTaskHandle     = osThreadNew(RenderTask, NULL, &renderTask_attributes);
	if(renderTaskHandle == NULL) while(1);
	ledTaskHandle        = osThreadNew(LedTask,    NULL, &ledTask_attributes);
	if(ledTaskHandle == NULL) while(1);
}

void MazeGenerate(void) {

	SEGGER_RTT_printf(0, "rng value: %d", RNG_Next());
    // Clear
    for(int r=0; r<=MAZE_H; r++) for(int c=0; c<MAZE_W; c++) maze.walls_h[r][c] = false;
    for(int r=0; r<MAZE_H; r++) for(int c=0; c<=MAZE_W; c++) maze.walls_v[r][c] = false;
    for(int r=0; r<MAZE_H; r++) for(int c=0; c<MAZE_W; c++) maze.holes[r][c] = false;

    // Exterior walls (HardEdged)
    for(int c=0; c<MAZE_W; c++) {
    	maze.walls_h[0][c] = true;
    	maze.walls_h[MAZE_H][c] = true;
    }
    for(int r=0; r<MAZE_H; r++) {
    	maze.walls_v[r][0] = true;
    	maze.walls_v[r][MAZE_W] = true;
    }

	// Interior wall
	for(int r=1; r<MAZE_H; r++) for(int c=0; c<MAZE_W; c++)
		if((RNG_Next() % 1000) < PR_WALL_1000) maze.walls_h[r][c] = true;
	for(int r=0; r<MAZE_H; r++) for(int c=1; c<MAZE_W; c++)
		if((RNG_Next() % 1000 < PR_WALL_1000)) maze.walls_v[r][c] = true;

	// Holes
	for(int r=0; r<MAZE_H; r++) for(int c=0; c<MAZE_W; c++)
		if((RNG_Next() % 1000) < PR_HOLE_1000) maze.holes[r][c] = true;

	// Clear 3x3 hole block around each waypoint cell
	for(int w=0; w<NUM_WAYPOINTS; w++) {
		int wc = waypoint_mm[w][0] / CELL_MM;  // column
    	int wr = waypoint_mm[w][1] / CELL_MM;  // row
    	for(int dr=-1; dr<=1; dr++) for(int dc=-1; dc<=1; dc++) {
    		int r = wr+dr, c = wc+dc;
    		if(r>=0 && r<MAZE_H && c>=0 && c<MAZE_W) maze.holes[r][c] = false;
    	}
    }
}


static uint16_t MazePixelColor(int16_t x, int16_t y) {
	if(x < 0 || x >= MAZE_PX_TOTAL || y < 0 || y >= MAZE_PX_TOTAL)
		return LCD_COLOR_BLACK;

	// Waypoint rings (skip #0, the drone's start): target = thick yellow,
	// others = thin green outline, both painted on top of maze.
	{
		int tgt = currentTargetWaypoint;
		if(tgt >= 1 && tgt < NUM_WAYPOINTS) {
			int wdx = x - wp_px[tgt][0], wdy = y - wp_px[tgt][1];
			int wd2 = wdx*wdx + wdy*wdy;
			if(wd2 <= wp_r2_outer && wd2 >= wp_r2_thk)
				return LCD_COLOR_YELLOW;
		}
		for(int i = 1; i < NUM_WAYPOINTS; i++) {
			if(i == tgt) continue;
			int wdx = x - wp_px[i][0], wdy = y - wp_px[i][1];
			int wd2 = wdx*wdx + wdy*wdy;
			if(wd2 <= wp_r2_outer && wd2 >= wp_r2_thn)
				return LCD_COLOR_GREEN;
		}
	}

	int c = x / CELL_PX;
	int r = y / CELL_PX;
	if(c >= MAZE_W) c = MAZE_W - 1;
	if(r >= MAZE_H) r = MAZE_H - 1;

	// Hole (drawn last in MazeRender, wins over walls)
	int cx = c * CELL_PX + CELL_PX/2;
	int cy = r * CELL_PX + CELL_PX/2;
	int dxh = x - cx, dyh = y - cy;
	if(maze.holes[r][c] && (dxh*dxh + dyh*dyh) <= HOLE_RADIUS_PX*HOLE_RADIUS_PX)
		return LCD_COLOR_RED;

	// Horizontal walls (top edge of cell r, and row r+1 for bottom edge)
	if(y == r * CELL_PX && maze.walls_h[r][c]) return LCD_COLOR_WHITE;
	{
		int y_wall = (r+1 == MAZE_H) ? (MAZE_PX_TOTAL - 1) : ((r+1) * CELL_PX);
		if(y == y_wall && maze.walls_h[r+1][c]) return LCD_COLOR_WHITE;
	}

	// Vertical walls (left edge of cell c, right edge c+1)
	if(x == c * CELL_PX && maze.walls_v[r][c]) return LCD_COLOR_WHITE;
	{
		int x_wall = (c+1 == MAZE_W) ? (MAZE_PX_TOTAL - 1) : ((c+1) * CELL_PX);
		if(x == x_wall && maze.walls_v[r][c+1]) return LCD_COLOR_WHITE;
	}

	return LCD_COLOR_BLACK;
}

// Per-row shell-span draw — only touches the annulus pixels, not the full bbox.
static void DrawWaypointShell(int idx) {
	if(idx < 0 || idx >= NUM_WAYPOINTS) return;
	const int cx = wp_px[idx][0];
	const int cy = wp_px[idx][1];
	const int R  = wp_radius_px;
	const int R2 = wp_r2_outer;
	const int Ri2 = wp_r2_thk;

	for(int y = cy - R; y <= cy + R; y++) {
		if(y < 0 || y >= MAZE_PX_TOTAL) continue;
		int dy2 = (y - cy) * (y - cy);
		int outerDx = (int)sqrtf((float)(R2 - dy2));
		int xL = cx - outerDx, xR = cx + outerDx;

		if(dy2 >= Ri2) {
			if(xL < 0) xL = 0;
			if(xR >= MAZE_PX_TOTAL) xR = MAZE_PX_TOTAL - 1;
			for(int x = xL; x <= xR; x++)
				frameBuffer[y * LCD_PIXEL_WIDTH + x] = MazePixelColor(x, y);
		} else {
			int innerDx = (int)sqrtf((float)(Ri2 - dy2));
			int xLi = cx - innerDx, xRi = cx + innerDx;
			int lo, hi;

			lo = xL;       hi = xLi - 1;
			if(lo < 0) lo = 0;
			if(hi >= MAZE_PX_TOTAL) hi = MAZE_PX_TOTAL - 1;
			for(int x = lo; x <= hi; x++)
				frameBuffer[y * LCD_PIXEL_WIDTH + x] = MazePixelColor(x, y);

			lo = xRi + 1;  hi = xR;
			if(lo < 0) lo = 0;
			if(hi >= MAZE_PX_TOTAL) hi = MAZE_PX_TOTAL - 1;
			for(int x = lo; x <= hi; x++)
				frameBuffer[y * LCD_PIXEL_WIDTH + x] = MazePixelColor(x, y);
		}
	}
}

// Ball vs. zero-thickness segment, inelastic normal, frictionless tangent.
static void ResolveSegment(DroneState_t *s, float sx, float sy, float ex, float ey) {
	const float R  = (float)DRONE_R_MM;
	const float R2 = R * R;

	float vx = ex - sx, vy = ey - sy;
	float wx = s->posX - sx, wy = s->posY - sy;
	float seg2 = vx*vx + vy*vy;
	float t = (seg2 > 0.0f) ? ((wx*vx + wy*vy) / seg2) : 0.0f;
	if(t < 0.0f) t = 0.0f;
	if(t > 1.0f) t = 1.0f;
	float cx = sx + t*vx, cy = sy + t*vy;

	float dx = s->posX - cx, dy = s->posY - cy;
	float d2 = dx*dx + dy*dy;
	if(d2 >= R2) return;

	float d = sqrtf(d2);
	float nx, ny;
	if(d > 0.001f) {
		nx = dx / d;  ny = dy / d;
	} else {
		// Degenerate: ball center on wall. Push back along velocity, or up.
		float vmag = sqrtf(s->velX*s->velX + s->velY*s->velY);
		if(vmag > 0.001f) { nx = -s->velX / vmag; ny = -s->velY / vmag; }
		else              { nx = 0.0f;            ny = -1.0f; }
	}

	float pen = R - d;
	s->posX += nx * pen;
	s->posY += ny * pen;

	float vn = s->velX * nx + s->velY * ny;
	if(vn < 0.0f) {
		s->velX -= vn * nx;
		s->velY -= vn * ny;
	}
}

static void ResolveWallCollisions(DroneState_t *s) {
	const float R = (float)DRONE_R_MM;

	int cc_min = (int)((s->posX - R) / CELL_MM);
	int cc_max = (int)((s->posX + R) / CELL_MM);
	int rr_min = (int)((s->posY - R) / CELL_MM);
	int rr_max = (int)((s->posY + R) / CELL_MM);
	if(cc_min < 0)        cc_min = 0;
	if(cc_max >= MAZE_W)  cc_max = MAZE_W - 1;
	if(rr_min < 0)        rr_min = 0;
	if(rr_max >= MAZE_H)  rr_max = MAZE_H - 1;

	// Horizontal walls: walls_h[r][c] spans x in [c, c+1]*CELL at y = r*CELL
	for(int r = rr_min; r <= rr_max + 1 && r <= MAZE_H; r++) {
		for(int c = cc_min; c <= cc_max && c < MAZE_W; c++) {
			if(!maze.walls_h[r][c]) continue;
			float y  = (float)(r * CELL_MM);
			float x0 = (float)(c * CELL_MM);
			float x1 = (float)((c + 1) * CELL_MM);
			ResolveSegment(s, x0, y, x1, y);
		}
	}

	// Vertical walls: walls_v[r][c] spans y in [r, r+1]*CELL at x = c*CELL
	for(int r = rr_min; r <= rr_max && r < MAZE_H; r++) {
		for(int c = cc_min; c <= cc_max + 1 && c <= MAZE_W; c++) {
			if(!maze.walls_v[r][c]) continue;
			float x  = (float)(c * CELL_MM);
			float y0 = (float)(r * CELL_MM);
			float y1 = (float)((r + 1) * CELL_MM);
			ResolveSegment(s, x, y0, x, y1);
		}
	}
}

void MazeRender(void) {
    // Walls
    for(int r=0; r<=MAZE_H; r++) {
        uint16_t y = (r == MAZE_H) ? (MAZE_PX_TOTAL - 1) : (r * CELL_PX);
        for(int c=0; c<MAZE_W; c++)
            if(maze.walls_h[r][c])
                LCD_Draw_Horizontal_Line(c*CELL_PX, y, CELL_PX, LCD_COLOR_WHITE);
    }

    for(int r=0; r<MAZE_H; r++)
    	for(int c=0; c<=MAZE_W; c++) {
    		uint16_t x = (c == MAZE_W) ? (MAZE_PX_TOTAL - 1) : (c * CELL_PX);
    		if(maze.walls_v[r][c])
    			LCD_Draw_Vertical_Line(x, r*CELL_PX, CELL_PX, LCD_COLOR_WHITE);
    	}

    // Holes
    for(int r=0; r<MAZE_H; r++)
    	for(int c=0; c<MAZE_W; c++)
    		if(maze.holes[r][c])
    			LCD_Draw_Circle_Fill(c*CELL_PX + CELL_PX/2, r*CELL_PX + CELL_PX/2,
    					HOLE_RADIUS_PX, LCD_COLOR_RED);
}

void GyroReaderTask(void *argument) {
	uint32_t tick = osKernelGetTickCount();
	const uint32_t period = 20;
	const int16_t DEADBAND = 250;

	// 500 samples × 5ms = 2.5s startup calibration. Board must be flat at boot.
	int32_t biasX = 0, biasY = 0;
	const int N = 500;
	for(int i = 0; i < N; i++) {
		biasX += Gyro_Get_X_Velocity();
		biasY += Gyro_Get_Y_Velocity();
		osDelay(5);
	}
	biasX /= N;
	biasY /= N;

	tick = osKernelGetTickCount();

	while(1) {
		int16_t rawX = Gyro_Get_X_Velocity();
		int16_t rawY = Gyro_Get_Y_Velocity();
		GyroData_t sample;
		sample.angVelX = rawX - biasX;
		sample.angVelY = rawY - biasY;

		if(sample.angVelX < DEADBAND && sample.angVelX > -DEADBAND) sample.angVelX = 0;
		if(sample.angVelY < DEADBAND && sample.angVelY > -DEADBAND) sample.angVelY = 0;

		osMutexAcquire(boardAngleMutex, osWaitForever);
		boardAngle = sample;
		osMutexRelease(boardAngleMutex);
		osEventFlagsSet(boardUpdateFlag, BOARD_UPDATE_FLAG);

		osDelayUntil(tick += period);
	}
}

void DisruptorTask(void *argument) {
	DisruptorState_t state = { .disruptorActive = false, .energy_mJ = MAX_ENERGY };
	bool pressed = false;
	bool prevPressed = false;
	uint32_t pressTime = 0;
	uint32_t activateTime = 0;

	const uint32_t DRAIN_PER_TICK = DISRUPTOR_POWER / (1000 / DISRUPTOR_PERIOD); // 100 mJ/tick
	const uint32_t RCHG_PER_TICK  = RECHARGE_RATE   / (1000 / DISRUPTOR_PERIOD); // 10 mJ/tick

	while (1) {
		// Wakes on button edge (sem from ISR) or on DISRUPTOR_PERIOD timeout
		osSemaphoreAcquire(buttonSemaphore, DISRUPTOR_PERIOD);
		pressed = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == PRESSED);

		if (pressed && !prevPressed) {
			pressTime = osKernelGetTickCount();
		} else if (!pressed && prevPressed){
			SEGGER_RTT_printf(0, "\nTime Pressed: %d ", osKernelGetTickCount() - pressTime);
		}
		prevPressed = pressed;

		// Activation
		if (pressed && !state.disruptorActive && state.energy_mJ >= MIN_ACTIVATION_ENERGY) {
			state.disruptorActive = true;
			activateTime = osKernelGetTickCount();
		}

		// Energy management
		if (state.disruptorActive) {
			uint32_t activeFor = osKernelGetTickCount() - activateTime;
			if (!pressed || state.energy_mJ < DRAIN_PER_TICK || activeFor >= DISRUPTOR_MAX_TIME) {
				state.disruptorActive = false;
			} else {
				state.energy_mJ -= DRAIN_PER_TICK;
			}
		} else {
			state.energy_mJ += RCHG_PER_TICK;
			if (state.energy_mJ > MAX_ENERGY)
				state.energy_mJ = MAX_ENERGY;
		}

		// Write state for PhysicsTask
		osMutexAcquire(disruptorMutex, osWaitForever);
		disruptorState = state;
		osMutexRelease(disruptorMutex);
	}
}

void PhysicsTask(void *argument) {
	// Tuning constants (see Configuration Data section of the writeup for ranges).
	const float PHYS_DT        = 0.02f;   // 1 / Physics.UpdateFrequency
	const float LPF_ALPHA      = 0.8f;    // 1-pole IIR on raw rate; cuts white noise power ~9x (~3x amplitude)
	const float TILT_DECAY     = 0.995f;  // leaks tilt toward 0 (~4 s time constant), bounds drift
	const float VEL_FRICTION   = 0.98f;   // per-tick velocity damping
	const float TILT_LIMIT_DEG = 45.0f;   // ≈ 90° physical at AngleGain=500
	// LSB → degrees per tick: 17.5 mdps/LSB · AngleGain/1000 · PHYS_DT
	const float scale = 17.5f / 1000.0f * (ANGLE_GAIN / 1000.0f) * PHYS_DT;

	static float tiltX = 0.0f, tiltY = 0.0f;
	static float fRateX = 0.0f, fRateY = 0.0f;

	DroneState_t state = {
			.onHole = false,
			.posX = 50.0f, .posY = 50.0f,
			.velX = 0.0f,  .velY = 0.0f,
			.waypointIndex = 1  // start at waypoint #0, next target is #1
	};

	while(1) {
		osEventFlagsWait(boardUpdateFlag, BOARD_UPDATE_FLAG, osFlagsWaitAny, osWaitForever);

		GyroData_t gyro;
		osMutexAcquire(boardAngleMutex, osWaitForever);
		gyro = boardAngle;
		osMutexRelease(boardAngleMutex);

		DisruptorState_t ds;
		osMutexAcquire(disruptorMutex, osWaitForever);
		ds = disruptorState;
		osMutexRelease(disruptorMutex);

		// LPF on rate before integration, to smooth jitter. Fazelinia et al. 2024
		// found white noise dominates a similar ST gyro (L3G4200D) for about the
		// first 10 s. The LPF doesn't remove slow drift: startup bias calibration,
		// the deadband and TILT_DECAY handle that.
		fRateX = LPF_ALPHA * fRateX + (1.0f - LPF_ALPHA) * (float)gyro.angVelY;
		fRateY = LPF_ALPHA * fRateY + (1.0f - LPF_ALPHA) * (float)gyro.angVelX;

		tiltX = (tiltX + fRateX * scale) * TILT_DECAY;
		tiltY = (tiltY + fRateY * scale) * TILT_DECAY;

		state.tiltExceeded = (tiltX >  TILT_LIMIT_DEG) || (tiltX < -TILT_LIMIT_DEG)
				          || (tiltY >  TILT_LIMIT_DEG) || (tiltY < -TILT_LIMIT_DEG);

		state.velX = (state.velX + GRAVITY * sinf(tiltX * M_PI / 180.0f) * PHYS_DT) * VEL_FRICTION;
		state.velY = (state.velY + GRAVITY * sinf(tiltY * M_PI / 180.0f) * PHYS_DT) * VEL_FRICTION;

		state.posX += state.velX * PHYS_DT;
		state.posY += state.velY * PHYS_DT;

		// Disruptor passthrough skips wall collision entirely. Two passes for corners.
		if(!ds.disruptorActive) {
			ResolveWallCollisions(&state);
			ResolveWallCollisions(&state);
		}

		// Defense-in-depth boundary clamp (NaN / runaway-velocity guard).
		if(state.posX < DRONE_R_MM)                  { state.posX = DRONE_R_MM;                  state.velX = 0; }
		if(state.posX > MAZE_MM_TOTAL - DRONE_R_MM)  { state.posX = MAZE_MM_TOTAL - DRONE_R_MM;  state.velX = 0; }
		if(state.posY < DRONE_R_MM)                  { state.posY = DRONE_R_MM;                  state.velY = 0; }
		if(state.posY > MAZE_MM_TOTAL - DRONE_R_MM)  { state.posY = MAZE_MM_TOTAL - DRONE_R_MM;  state.velY = 0; }

		// While-loop so a single tick advances through every overlapping waypoint
		// (writeup pg 6: 90mm rings at 80mm spacing overlap 2-4 deep at the center).
		while(state.waypointIndex < NUM_WAYPOINTS) {
			float wx = (float)waypoint_mm[state.waypointIndex][0];
			float wy = (float)waypoint_mm[state.waypointIndex][1];
			float dx = state.posX - wx, dy = state.posY - wy;
			float wr = (float)(WAYPOINT_DIA_MM / 2);
			if(dx*dx + dy*dy >= wr*wr) break;
			SEGGER_RTT_printf(0, "[phys] hit waypoint %u\n", state.waypointIndex);
			state.waypointIndex++;
		}

		state.onHole = false;
		if(!ds.disruptorActive) {
			int cc = (int)(state.posX / CELL_MM);
			int cr = (int)(state.posY / CELL_MM);
			if(cc >= 0 && cc < MAZE_W && cr >= 0 && cr < MAZE_H && maze.holes[cr][cc]) {
				float hx = (float)(cc * CELL_MM) + (float)CELL_MM * 0.5f;
				float hy = (float)(cr * CELL_MM) + (float)CELL_MM * 0.5f;
				float dx = state.posX - hx, dy = state.posY - hy;
				float r  = (float)HOLE_R_MM_X10 * 0.1f;
				if(dx*dx + dy*dy < r*r) state.onHole = true;
			}
		}

		osMutexAcquire(physicsMutex, osWaitForever);
		droneState = state;
		osMutexRelease(physicsMutex);

		osEventFlagsSet(physicsUpdateFlag, PHYSICS_UPDATE_FLAG);
	}
}

void GameTask(void *argument) {
	GameData_t local = {
			.status = GAME_RUNNING,
			.elapsedMs = 0,
			.remainingMs = TIME_TO_COMPLETE_MS,
			.nextWaypointIdx = 1,
			.scoreMs = 0
	};
	uint32_t startTick = 0;
	bool started = false;

	while(1) {
		osEventFlagsWait(physicsUpdateFlag, PHYSICS_UPDATE_FLAG, osFlagsWaitAny, osWaitForever);

		DroneState_t s;
		osMutexAcquire(physicsMutex, osWaitForever);
		s = droneState;
		osMutexRelease(physicsMutex);

		if(!started) {
			startTick = osKernelGetTickCount();
			started = true;
		}

		if(local.status == GAME_RUNNING) {
			local.elapsedMs = osKernelGetTickCount() - startTick;
			local.remainingMs = (local.elapsedMs >= TIME_TO_COMPLETE_MS)
					? 0 : (TIME_TO_COMPLETE_MS - local.elapsedMs);
			local.nextWaypointIdx = s.waypointIndex;

			if(s.waypointIndex >= NUM_WAYPOINTS) {
				local.status = GAME_WON;
				local.scoreMs = local.elapsedMs;
				SEGGER_RTT_printf(0, "[game] WON in %lu ms\n", local.scoreMs);
			} else if(s.onHole) {
				local.status = GAME_LOST_HOLE;
				SEGGER_RTT_printf(0, "[game] LOST: fell into hole at %lu ms\n", local.elapsedMs);
			} else if(s.tiltExceeded) {
				local.status = GAME_LOST_TILT;
				SEGGER_RTT_printf(0, "[game] LOST: excessive tilt\n");
			} else if(local.elapsedMs >= TIME_TO_COMPLETE_MS) {
				local.status = GAME_LOST_TIMEOUT;
				SEGGER_RTT_printf(0, "[game] LOST: timeout\n");
			}
		}

		osMutexAcquire(gameDataMutex, osWaitForever);
		gameData = local;
		osMutexRelease(gameDataMutex);

		osEventFlagsSet(gameUpdateFlag, GAME_UPDATE_FLAG);
	}
}

void RenderTask(void *argument) {
	const float   SCALE = (float)MAZE_PX_TOTAL / (float)MAZE_MM_TOTAL;
	const int16_t R     = DRONE_R_PX;
	const int16_t R2    = R * R;

	int16_t prevPx = -1, prevPy = -1;
	int renderedWaypointIdx = -1;

	LCD_Clear(0, LCD_COLOR_BLACK);
	LCD_SetFont(&Font16x24);
	MazeRender();
	for(int i = 1; i < NUM_WAYPOINTS; i++) DrawWaypointShell(i);
	renderedWaypointIdx = currentTargetWaypoint;

	while(1) {
		osEventFlagsWait(gameUpdateFlag, GAME_UPDATE_FLAG, osFlagsWaitAny, osWaitForever);

		GameData_t gd;
		osMutexAcquire(gameDataMutex, osWaitForever);
		gd = gameData;
		osMutexRelease(gameDataMutex);

		if(gd.status != GAME_RUNNING) {
			static GameStatus_t paintedStatus = GAME_RUNNING;
			if(paintedStatus != gd.status) {
				uint16_t color = (gd.status == GAME_WON) ? LCD_COLOR_GREEN : LCD_COLOR_RED;
				FastFillRect(0, 0, LCD_PIXEL_WIDTH, LCD_PIXEL_HEIGHT, color);
				if(gd.status == GAME_WON) {
					DrawString180(67, 120, "YOU WIN", LCD_COLOR_WHITE);
					DrawString180(30, 160, "SCORE:", LCD_COLOR_WHITE);
					DrawNumber180(130, 160, gd.scoreMs, LCD_COLOR_WHITE);
					DrawString180(30, 200, "ms", LCD_COLOR_WHITE);
				} else if(gd.status == GAME_LOST_HOLE) {
					DrawString180(36, 140, "FELL IN HOLE", LCD_COLOR_WHITE);
				} else if(gd.status == GAME_LOST_TILT) {
					DrawString180(20, 140, "TILT GAMEOVER", LCD_COLOR_WHITE);
				} else {
					DrawString180(67, 140, "TIMEOUT", LCD_COLOR_WHITE);
				}
				paintedStatus = gd.status;
			}
			continue;
		}

		DroneState_t state;
		osMutexAcquire(physicsMutex, osWaitForever);
		state = droneState;
		osMutexRelease(physicsMutex);

		DisruptorState_t ds;
		osMutexAcquire(disruptorMutex, osWaitForever);
		ds = disruptorState;
		osMutexRelease(disruptorMutex);

		uint16_t ballColor = ds.disruptorActive ? LCD_COLOR_MAGENTA : LCD_COLOR_CYAN;
		static uint16_t prevBallColor = 0;
		bool colorChanged = (ballColor != prevBallColor);

		// Waypoint advance: redraw the old + new shells, then re-blit the ball
		// over them so the shell redraw can't punch a hole through the sprite.
		if((int)gd.nextWaypointIdx != renderedWaypointIdx) {
			int oldIdx = renderedWaypointIdx;
			currentTargetWaypoint = gd.nextWaypointIdx;
			if(oldIdx >= 0 && oldIdx < NUM_WAYPOINTS)
				DrawWaypointShell(oldIdx);
			if((int)gd.nextWaypointIdx < NUM_WAYPOINTS)
				DrawWaypointShell(gd.nextWaypointIdx);
			renderedWaypointIdx = gd.nextWaypointIdx;
			if(prevPx >= 0)
				LCD_Draw_Circle_Fill(prevPx, prevPy, R, ballColor);
		}

		int16_t px = (int16_t)(state.posX * SCALE);
		int16_t py = (int16_t)(state.posY * SCALE);

		if(px != prevPx || py != prevPy || colorChanged) {
			if(prevPx < 0 || colorChanged) {
				// First frame or disruptor toggled — can't crescent-diff a recolor.
				LCD_Draw_Circle_Fill(px, py, R, ballColor);
			} else {
				// Crescent diff: only touch pixels in inOld XOR inNew.
				int16_t x0 = (px < prevPx ? px : prevPx) - R;
				int16_t x1 = (px > prevPx ? px : prevPx) + R;
				int16_t y0 = (py < prevPy ? py : prevPy) - R;
				int16_t y1 = (py > prevPy ? py : prevPy) + R;

				for(int16_t y = y0; y <= y1; y++) {
					int16_t dyN = y - py,    dyO = y - prevPy;
					int16_t dyN2 = dyN*dyN,  dyO2 = dyO*dyO;
					for(int16_t x = x0; x <= x1; x++) {
						int16_t dxN = x - px, dxO = x - prevPx;
						bool inN = (dxN*dxN + dyN2) <= R2;
						bool inO = (dxO*dxO + dyO2) <= R2;
						if(inN && !inO)      LCD_Draw_Pixel(x, y, ballColor);
						else if(inO && !inN) LCD_Draw_Pixel(x, y, MazePixelColor(x, y));
					}
				}
			}
			prevPx = px;
			prevPy = py;
		}
		prevBallColor = ballColor;

		// HUD energy bar: incremental left-edge fill/clear on width change.
		static int prevBarW = -1;
		const int BAR_Y = MAZE_PX_TOTAL;
		const int BAR_H = LCD_PIXEL_HEIGHT - MAZE_PX_TOTAL;
		int barW = (int)(((uint32_t)ds.energy_mJ * LCD_PIXEL_WIDTH) / MAX_ENERGY);

		if(barW != prevBarW) {
			if(prevBarW < 0) {
				FastFillRect(LCD_PIXEL_WIDTH - barW, BAR_Y, barW, BAR_H, LCD_COLOR_GREEN);
			} else if(barW > prevBarW) {
				FastFillRect(LCD_PIXEL_WIDTH - barW, BAR_Y, barW - prevBarW, BAR_H, LCD_COLOR_GREEN);
			} else {
				FastFillRect(LCD_PIXEL_WIDTH - prevBarW, BAR_Y, prevBarW - barW, BAR_H, LCD_COLOR_BLACK);
			}
			prevBarW = barW;
		}
	}
}

void LedTask(void *argument) {
	// 1ms tick at BelowNormal priority — runs in CPU slack between higher tasks.
	// Green: 10-phase software PWM (100Hz, duty ∝ energy/MaxEnergy).
	// Red:   off ≥ MinActivation, else flash with period = (MIN-energy)/10 ms.
	uint32_t tick = osKernelGetTickCount();
	const uint32_t period = 1;
	uint32_t phase = 0;
	uint32_t redPhase = 0;

	while(1) {
		uint32_t energy = disruptorState.energy_mJ;  // lock-free uint32 snapshot

		uint32_t duty = (energy * 10u) / MAX_ENERGY;
		HAL_GPIO_WritePin(GREEN_LED_PORT, GREEN_LED_PIN,
				(phase < duty) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		phase = (phase + 1u) % 10u;

		if(energy >= MIN_ACTIVATION_ENERGY) {
			HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN, GPIO_PIN_RESET);
			redPhase = 0;
		} else {
			uint32_t periodTicks = (MIN_ACTIVATION_ENERGY - energy) / 10u;
			if(periodTicks < 2u) periodTicks = 2u;
			uint32_t half = periodTicks / 2u;
			if(half < 1u) half = 1u;
			HAL_GPIO_WritePin(RED_LED_PORT, RED_LED_PIN,
					(redPhase < half) ? GPIO_PIN_SET : GPIO_PIN_RESET);
			redPhase = (redPhase + 1u) % periodTicks;
		}

		osDelayUntil(tick += period);
	}
}

void RunDemoForLCD(void)
{
	LCD_Clear(0,LCD_COLOR_WHITE);
	QuickDemo();
}

void EXTI0_IRQHandler(void) {
	__HAL_GPIO_EXTI_CLEAR_FLAG(GPIO_PIN_0);
	osSemaphoreRelease(buttonSemaphore);
}

