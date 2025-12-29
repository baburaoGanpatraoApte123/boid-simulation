#include "raylib.h"
#include "raymath.h"
#include<stdio.h>

//---------------------------------
//CONSTANTS

#define SCREEN_WIDTH 1400
#define SCREEN_HEIGHT 1000
#define BOID_COUNT 1500
#define BOID_RADIUS 8.0f
#define PERCEPTION_RADIUS 50.0f
#define COHESION_RADIUS 40.0f
#define MAX_SPEED 6.0f
#define MAX_FORCE 0.1f

//--------------------------------


typedef struct Boid
{
    Vector2 position;
    Vector2 velocity;
    Vector2 acceleration;
    Color col;
}Boid;

typedef struct circleObstacle
{
    /* data */
    Vector2 posOfCenter;
    Color col;
    float radius;
}circleObstacle;

circleObstacle makeCircleObstacle(float x, float y, float rad){
    circleObstacle circle;
    circle.posOfCenter = (Vector2){x, y};
    circle.radius = rad;

    return circle;
}

Boid makeBoid(float x, float y){

    Boid ret;

    ret.position = (Vector2){x,y};
    
    ret.velocity = (Vector2){(float)GetRandomValue(-2,2), (float)GetRandomValue(-2,2)};

    ret.acceleration = (Vector2){0,0};

    return ret;
}

Boid CreateBoid(){
    Boid ret;

    ret.position = (Vector2){(float)GetRandomValue(0,SCREEN_WIDTH), (float)GetRandomValue(0, SCREEN_HEIGHT)};
    
    ret.velocity = (Vector2){(float)GetRandomValue(-6,6), (float)GetRandomValue(-6,6)};

    ret.acceleration = (Vector2){0,0};

    return ret;
}

//to make the boid look like an arrowhead or 'dart'
void drawDartBoid(Boid *b){
    //Dimensions of dart
    float noseLen = BOID_RADIUS*3.0f;
    float tailOffSet = BOID_RADIUS*0.7f;
    float tailWidth = BOID_RADIUS*1.0f;

    //heading angle
    //same logic
    //but we do not multiply by 180/PI, since Vector2Rotate takes Radian parameter
    float angle = atan2f(b->velocity.y, b->velocity.x);

    //defining the 3 vertices of triangle
    Vector2 localTip = (Vector2){noseLen, 0.0f};
    Vector2 localTail1 = (Vector2){-tailOffSet, -tailWidth};
    Vector2 localTail2 = (Vector2){-tailOffSet, tailWidth};

    //rotate the points
    Vector2 vTip = Vector2Add(b->position, Vector2Rotate(localTip, angle));
    Vector2 vTail1 = Vector2Add(b->position, Vector2Rotate(localTail1, angle));
    Vector2 vTail2 = Vector2Add(b->position, Vector2Rotate(localTail2, angle));

    //getting the gradient color
    unsigned char r = (unsigned char)((b->velocity.x + MAX_SPEED) * (255.0f / (2*MAX_SPEED)));
    unsigned char g = (unsigned char)((b->velocity.y + MAX_SPEED) * (255.0f / (2*MAX_SPEED)));
    Color boidColor = (Color){r, g, 200, 255};

    //draw the triangle
    DrawTriangle(vTip, vTail1, vTail2, boidColor);
}

//SEPARATION
Vector2 computerSeparation(Boid *flock, Boid *self,int flockCount){
    Vector2 steering = {0,0};

    int count = 0;

    for(int i = 0; i < flockCount; i++){
        Boid *checkingBoid = &flock[i];

        //don't check self
        if(self != checkingBoid){
            float distanceToCheckingBoid = Vector2Distance(checkingBoid->position, self->position);

            if(distanceToCheckingBoid <= PERCEPTION_RADIUS && distanceToCheckingBoid > 0.0f){

                //Giving it approx 240degree vision:-

                //GET direction to neightbour
                Vector2 dirToNeigh = Vector2Subtract(checkingBoid->position, self->position);
                dirToNeigh = Vector2Normalize(dirToNeigh);

                //GET current forward direction
                Vector2 selfForward = Vector2Normalize(self->velocity);

                //DOT PRODUCT the two direction vectors
                float dotAngle = Vector2DotProduct(selfForward, dirToNeigh);

                //run logic if dot is > -0.5 (240 deg)
                if(dotAngle > -0.5f){

                    //vector pointing away from checkingBoid
                    Vector2 away = Vector2Subtract(self->position, checkingBoid->position);

                    //normalize it OR make it unit vector to get direction only
                    away = Vector2Normalize(away);

                    //weighting it
                    away = Vector2Scale(away, 50.0f/(distanceToCheckingBoid*distanceToCheckingBoid));

                    //add to steering
                    steering = Vector2Add(steering, away);
                    count++;
                }
            }
        }

    }
    
    //implementing Reynold's Steering Formula.
    //Reynold's Steering Formula states that :-
    //  Steering Force = Desired Velocity - Current VElocity

    if(count > 0){
        //averaging the vectors, since there can be many boids in pereception_bubble
        steering = Vector2Scale(steering, 1.0f/(float)count);

        //get the direction of this steering, and move in it at max speed
        steering = Vector2Normalize(steering);
        steering = Vector2Scale(steering, MAX_FORCE);

        //reynold's formula
        steering = Vector2Subtract(steering, self->velocity);

        //limit force for smooth turn
        if(Vector2Length(steering) > MAX_FORCE){
            steering = Vector2Normalize(steering);
            steering = Vector2Scale(steering, MAX_FORCE);
        }

    }
    return steering;
}

//to align the boids
//Rule #2 : alignment
Vector2 computeAlignment(Boid *flock, Boid *self, int flockCount){
    Vector2 sum = {0,0};
    int count = 0;

    for(int i = 0; i < flockCount; i++){
        Boid *BoidToCheck = &flock[i];

        if(BoidToCheck != self){
            float distanceToBoidToCheck = Vector2Distance(BoidToCheck->position, self->position);

            //if withing radius of perception
            if(distanceToBoidToCheck < PERCEPTION_RADIUS && distanceToBoidToCheck > 0.0f){

                //Giving it approx 240degree vision:-

                //GET direction to neightbour
                Vector2 dirToNeigh = Vector2Subtract(BoidToCheck->position, self->position);
                dirToNeigh = Vector2Normalize(dirToNeigh);

                //GET current forward direction
                Vector2 selfForward = Vector2Normalize(self->velocity);

                //DOT PRODUCT the two direction vectors
                float dotAngle = Vector2DotProduct(selfForward, dirToNeigh);

                //run logic if dot is > -0.5 (240 deg)
                if(dotAngle > -0.5f){

                    sum = Vector2Add(sum, BoidToCheck->velocity);
                    count++;
                }
            }
        }
    }

    Vector2 steering = {0,0};

    if(count > 0){
        //avg velo of neighbours
        sum = Vector2Scale(sum, 1.0f/(float)count);

        //the avg is the desired velocity in this case
        sum = Vector2Normalize(sum);
        sum = Vector2Scale(sum, MAX_SPEED);

        //reynolds steering formula
        steering = Vector2Subtract(sum, self->velocity);

        //smooth turning
        if(Vector2Length(steering) > MAX_FORCE){
            steering = Vector2Normalize(steering);
            steering = Vector2Scale(steering, MAX_FORCE);
        }
    }
    return steering;
}

//Rule #3: Cohesion...go towards center or average center of neighbours
Vector2 computeCohesion(Boid *flock, Boid *self, int flockCount){
    Vector2 centerOfMass = {0,0};
    int count = 0;

    for(int i = 0; i < flockCount; i++){
        Boid *boidToCheck = &flock[i];

        if(boidToCheck != self){
            float distToBoidToCheck = Vector2Distance(boidToCheck->position, self->position);

            if((distToBoidToCheck < COHESION_RADIUS) && (distToBoidToCheck > 0.0f)){

                //Giving it approx 240degree vision:-

                //GET direction to neightbour
                Vector2 dirToNeigh = Vector2Subtract(boidToCheck->position, self->position);
                dirToNeigh = Vector2Normalize(dirToNeigh);

                //GET current forward direction
                Vector2 selfForward = Vector2Normalize(self->velocity);

                //DOT PRODUCT the two direction vectors
                float dotAngle = Vector2DotProduct(selfForward, dirToNeigh);

                //run logic if dot is > -0.5 (240 deg)
                if(dotAngle > -0.5f){

                    centerOfMass = Vector2Add(centerOfMass, boidToCheck->position);
                    count++;
                }
            }
        }
    }

    if(count > 0){
        //average position
        centerOfMass = Vector2Scale(centerOfMass, 1.0f/(float)count);

        //vector towards that position/CoM
        Vector2 desired = Vector2Subtract(self->position, centerOfMass);

        //move to that location at max speed
        desired = Vector2Normalize(desired);
        desired = Vector2Scale(desired, MAX_SPEED);

        //reynold's steering formula
        Vector2 steering = Vector2Subtract(desired, self->velocity);

        //force limitter
        if(Vector2Length(steering) > MAX_FORCE){
            steering = Vector2Normalize(steering);
            steering = Vector2Scale(steering, MAX_FORCE);
        }
        return steering;
    }
    return (Vector2){0,0};

}

//Implementing all three rules in one
Vector2 computeSepAliCoh(Boid *flock, Boid *self, int flockCount){
    Vector2 steering={0,0};

    Vector2 steerSep = {0,0};
    Vector2 steerAli = {0,0};
    Vector2 steerAliSum = {0,0};
    Vector2 steerCoh = {0,0};
    Vector2 com = {0,0};

    int countSep = 0;
    int countAli = 0;
    int countCoh = 0;

    for(int i = 0; i < flockCount; i++){
        Boid *checkingBoid = &flock[i];

        //don't check self
        if(self != checkingBoid){
            float distToCheckingBoid = Vector2Distance(self->position, checkingBoid->position);

            if((distToCheckingBoid > PERCEPTION_RADIUS) || (distToCheckingBoid <= 0)) continue;

            //Giving it approx 240degree vision:-

                //GET direction to neightbour
                Vector2 dirToNeigh = Vector2Subtract(checkingBoid->position, self->position);
                dirToNeigh = Vector2Normalize(dirToNeigh);

                //GET current forward direction
                Vector2 selfForward = Vector2Normalize(self->velocity);

                //DOT PRODUCT the two direction vectors
                float dotAngle = Vector2DotProduct(selfForward, dirToNeigh);

                //run logic if dot is > -0.5 (240 deg)
                if(dotAngle > -0.5f){
                    //vector pointing away from checkingBoid
                    Vector2 away = Vector2Subtract(self->position, checkingBoid->position);

                    //normalize it OR make it unit vector to get direction only
                    away = Vector2Normalize(away);

                    //weighting it
                    away = Vector2Scale(away, 100.0f/(distToCheckingBoid*distToCheckingBoid));

                    //add to steering
                    steering = Vector2Add(steering, away);
                    countSep++;

                    //ALIGNMENT:-

                    steerAliSum = Vector2Add(steerAliSum, checkingBoid->velocity);
                    countAli++;

                }

            if((distToCheckingBoid<COHESION_RADIUS) && (distToCheckingBoid > 0.0f)){
                //Giving it approx 240degree vision:-

                //GET direction to neightbour
                Vector2 dirToNeigh = Vector2Subtract(checkingBoid->position, self->position);
                dirToNeigh = Vector2Normalize(dirToNeigh);

                //GET current forward direction
                Vector2 selfForward = Vector2Normalize(self->velocity);

                //DOT PRODUCT the two direction vectors
                float dotAngle = Vector2DotProduct(selfForward, dirToNeigh);

                //run logic if dot is > -0.5 (240 deg)
                if(dotAngle > -0.5f){
                    com = Vector2Add(com,checkingBoid->position);
                    countCoh++;
                }
            }

        }
    }

    if(countSep > 0){
        //averaging the vectors, since there can be many boids in pereception_bubble
        steerSep = Vector2Scale(steerSep, 1.0f/(float)countSep);

        //get the direction of this steering, and move in it at max speed
        steerSep = Vector2Normalize(steerSep);
        steerSep = Vector2Scale(steerSep, MAX_FORCE);

        //reynold's formula
        steerSep = Vector2Subtract(steerSep, self->velocity);

        //limit force for smooth turn
        if(Vector2Length(steerSep) > MAX_FORCE){
            steerSep = Vector2Normalize(steerSep);
            steerSep = Vector2Scale(steerSep, MAX_FORCE);
        }
    }
    if(countAli > 0){
        //avg velo of neighbours
        steerAliSum = Vector2Scale(steerAliSum, 1.0f/(float)countAli);

        //the avg is the desired velocity in this case
        steerAliSum = Vector2Normalize(steerAliSum);
        steerAliSum = Vector2Scale(steerAliSum, MAX_SPEED);

        //reynolds steering formula
        steerAli = Vector2Subtract(steerAliSum, self->velocity);

        //smooth turning
        if(Vector2Length(steerAli) > MAX_FORCE){
            steerAli = Vector2Normalize(steerAli);
            steerAli = Vector2Scale(steerAli, MAX_FORCE);
        }
    }

    if(countCoh>0){
        //average position
        com = Vector2Scale(com, 1.0f/(float)countCoh);

        //vector towards that position/CoM
        Vector2 desired = Vector2Subtract(self->position, com);

        //move to that location at max speed
        desired = Vector2Normalize(desired);
        desired = Vector2Scale(desired, MAX_SPEED);

        //reynold's steering formula
        Vector2 steerCoh = Vector2Subtract(desired, self->velocity);

        //force limitter
        if(Vector2Length(steerCoh) > MAX_FORCE){
            steerCoh = Vector2Normalize(steerCoh);
            steerCoh = Vector2Scale(steerCoh, MAX_FORCE);
        }
    }

    steerSep = Vector2Scale(steerSep, 4.5f);
    steerAli = Vector2Scale(steerAli, 1.5f);
    steerCoh = Vector2Scale(steerCoh, 1.2f);

    steering = Vector2Add(steerSep, steerAli);
    steering = Vector2Add(steering, steerCoh);

    return steering;
}

//Extra # : add mouse pointer as hunter
Vector2 computeMouseEnmity(Boid *self, Vector2 mousePos, int flockCount){
    Vector2 steering = {0,0};

    float distToMouse = Vector2Distance(self->position, mousePos);

    if((distToMouse < PERCEPTION_RADIUS) && (distToMouse > 0)){
        Vector2 away = Vector2Subtract(self->position, mousePos);

        away = Vector2Normalize(away);

        away = Vector2Scale(away, MAX_FORCE);
        steering = away;
    }
    return steering;
}

//Extra # : obstacles
Vector2 computeObstacleEnmity(Boid *self, circleObstacle *obs, int obstCount){
    Vector2 steering = {0,0};
    
    for(int i = 0; i < obstCount; i++){
        circleObstacle *currObs = &obs[i];
        float distToCircle = Vector2Distance(self->position, currObs->posOfCenter)-currObs->radius;

        if((distToCircle < PERCEPTION_RADIUS) && (distToCircle > 0)){
            Vector2 away = Vector2Subtract(self->position, currObs->posOfCenter);

            away = Vector2Normalize(away);

            away = Vector2Scale(away, MAX_FORCE);
            steering = away;
        }
    }
    return steering;
}

//by Euler Integration
void updateBoid(Boid *boid){
    //velocity = velocity + acceleration
    boid->velocity = Vector2Add(boid->velocity, boid->acceleration);


    //readding speed to avoid slowing down or stasis
    float currentSpeed = Vector2Length(boid->velocity);

    //if it is too slow, crank it back up
    if(currentSpeed < 2.0f){
        boid->velocity = Vector2Normalize(boid->velocity);//direction
        boid->velocity = Vector2Scale(boid->velocity, 2.0f);//bring it to min speed
    }

    //if it is too fast, slow it down
    else if(currentSpeed > MAX_SPEED){
        boid->velocity = Vector2Normalize(boid->velocity);//direction
        boid->velocity = Vector2Scale(boid->velocity, MAX_SPEED);//bring it to max speed
    }


    //position = position + velocity
    boid->position = Vector2Add(boid->velocity, boid->position);

    //resetting accelearation
    boid->acceleration = Vector2Zero();


    //screen Wrapping
    if(boid->position.x > SCREEN_WIDTH){
        boid->position.x = 0; 
    }if(boid->position.x < 0){
        boid->position.x = SCREEN_WIDTH;
    }if(boid->position.y > SCREEN_HEIGHT){
        boid->position.y = 0; 
    }if(boid->position.y < 0){
        boid->position.y = SCREEN_HEIGHT;
    }

    
}


//------------------------------------------------------------------------------------
// Program main entry point
//------------------------------------------------------------------------------------
int main(void)
{
    // Initialization
    //--------------------------------------------------------------------------------------
    const int screenWidth = SCREEN_WIDTH;
    const int screenHeight = SCREEN_HEIGHT;

    InitWindow(screenWidth, screenHeight, "Boids - Swarm!!");

    SetTargetFPS(60);               // Set our game to run at 60 frames-per-second

    //obstalces
    circleObstacle obstacles[3];

    //this is the flock of BOIDS
    Boid flock[BOID_COUNT];

    for(int i = 0; i < BOID_COUNT; i++){
        flock[i] = CreateBoid();
    }

    //--------------------------------------------------------------------------------------
    obstacles[0] = (circleObstacle){(Vector2){300,400}, RED, 40.0f};
    obstacles[1] = (circleObstacle){(Vector2){900,600}, PINK, 30.0f};
    obstacles[2] = (circleObstacle){(Vector2){600,200}, WHITE, 50.0f};

    // Main game loop
    while (!WindowShouldClose())    // Detect window close button or ESC key
    {
        // Update
        //----------------------------------------------------------------------------------
        // TODO: Update your variables here

        for(int i = 0; i < BOID_COUNT; i++){

            //get force of steer
            Vector2 steerForceOfSepAliCoh = computeSepAliCoh(flock, &flock[i], BOID_COUNT);
            Vector2 steerForceOfMouse = computeMouseEnmity(&flock[i], GetMousePosition(), BOID_COUNT);
            Vector2 steerForceOfObstacle = computeObstacleEnmity(&flock[i], obstacles, 3);

            //apply force, with weighting. i.e. : Seperation is MORE IMPORTANT than alignment
            steerForceOfMouse = Vector2Scale(steerForceOfMouse, 4.0f);
            steerForceOfObstacle = Vector2Scale(steerForceOfObstacle, 2.5f);
            steerForceOfSepAliCoh = Vector2Scale(steerForceOfSepAliCoh, 1.0f);

            //apply forces
            flock[i].acceleration = Vector2Add(flock[i].acceleration, steerForceOfSepAliCoh);
            flock[i].acceleration = Vector2Add(flock[i].acceleration, steerForceOfMouse);
            flock[i].acceleration = Vector2Add(flock[i].acceleration,steerForceOfObstacle);


            //update physics
            updateBoid(&flock[i]);

        }

        //----------------------------------------------------------------------------------

        // Draw
        //----------------------------------------------------------------------------------
        BeginDrawing();

            ClearBackground(BLACK);

            DrawFPS(5,0);
            

            //Drawing Boids or the flock in itself
            for(int i = 0; i < BOID_COUNT; i++){
                drawDartBoid(&flock[i]);
            }

            // drawing obstacles
            for(int i = 0; i < 3; i++){
                DrawCircle(obstacles[i].posOfCenter.x,obstacles[i].posOfCenter.y,obstacles[i].radius,obstacles[i].col);
            }


        EndDrawing();
        //----------------------------------------------------------------------------------
    }

    // De-Initialization
    //--------------------------------------------------------------------------------------
    CloseWindow();        // Close window and OpenGL context
    //--------------------------------------------------------------------------------------

    return 0;
}