/*
 * ApplicationCode.h
 *
 *  Created on: Nov 14, 2023
 *      Author: xcowa
 */

#ifndef INC_APPLICATIONCODE_H_
#define INC_APPLICATIONCODE_H_

#include <math.h>
#include "LCD_Driver.h"
#include "Gyro_Driver.h"
#include "RNG_Driver.h"
#include "cmsis_os.h"
#include "stdbool.h"

#define 	BOARD_UPDATE_FLAG 		(1 << 0)
#define		PHYSICS_UPDATE_FLAG		(1 << 0)
#define		GAME_UPDATE_FLAG		(1 << 0)
#define		BUTTON_PORT 			GPIOA
#define 	BUTTON_PIN				GPIO_PIN_0
#define		GREEN_LED_PORT			GPIOG
#define		GREEN_LED_PIN			GPIO_PIN_13
#define		RED_LED_PORT			GPIOG
#define		RED_LED_PIN				GPIO_PIN_14
#define 	PRESSED					1
#define 	UNPRESSED				0

// Disruptor
#define 	MAX_ENERGY				15000
#define		MIN_ACTIVATION_ENERGY	6000
#define		DISRUPTOR_POWER			10000
#define		RECHARGE_RATE			1000
#define		DISRUPTOR_MAX_TIME		1000
#define		DISRUPTOR_PERIOD		10

// Physics
#define		GRAVITY					9800.0f
#define		ANGLE_GAIN				500

// Maze
#define		MAZE_W					15
#define		MAZE_H					15
#define		CELL_MM					12
#define 	MAZE_MM_TOTAL			180
#define 	MAZE_PX_TOTAL			240
#define		CELL_PX					16
#define		HOLE_RADIUS_PX 			8
#define		HOLE_R_MM_X10			55   // 5.5 mm scaled by 10 to stay integer
#define		PR_WALL_1000			100
#define		PR_HOLE_1000			200
#define		TIME_TO_COMPLETE_MS		30000
#define 	MM_TO_PX(mm)			((uint16_t)(((mm) * MAZE_PX_TOTAL) / MAZE_MM_TOTAL))

// Waypoints (mm)
#define 	NUM_WAYPOINTS 			4
#define		WAYPOINT_DIA_MM			90

// Drone
#define		DRONE_R_PX				7
#define		DRONE_R_MM				5

// Shared data structures
typedef struct {
	int16_t angVelX;
	int16_t angVelY;
} GyroData_t;

typedef struct {
	bool 		disruptorActive;
	uint32_t 	energy_mJ;
} DisruptorState_t;

typedef struct {
	float 		posX, posY;
	float 		velX, velY;
	bool 		onHole;
	bool 		tiltExceeded;
	uint8_t 	waypointIndex;
} DroneState_t;

typedef struct {
	bool walls_h[MAZE_H + 1][MAZE_W];
	bool walls_v[MAZE_H][MAZE_W + 1];
	bool holes[MAZE_H][MAZE_W];
} Maze_t;

typedef enum {
	GAME_RUNNING,
	GAME_WON,
	GAME_LOST_HOLE,
	GAME_LOST_TIMEOUT,
	GAME_LOST_TILT
} GameStatus_t;

typedef struct {
	GameStatus_t status;
	uint32_t     elapsedMs;
	uint32_t     remainingMs;
	uint8_t      nextWaypointIdx;  // 1..3 during play; NUM_WAYPOINTS when all hit
	uint32_t     scoreMs;          // final elapsed on WON; 0 otherwise
} GameData_t;

extern Maze_t maze;
extern const uint16_t waypoint_mm[NUM_WAYPOINTS][2];

// Function prototypes
void ApplicationInit(void);
void ApplicationInitTasks(void);
void RunDemoForLCD(void);
void GyroReaderTask(void *argument);
void DisruptorTask(void *argument);
void PhysicsTask(void *argument);
void GameTask(void *argument);
void RenderTask(void *argument);
void LedTask(void *argument);
void MazeGenerate(void);
void MazeRender(void);

#endif /* INC_APPLICATIONCODE_H_ */
