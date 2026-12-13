#include "Pong.hpp"
#include <Pulse.hpp>

Pong::Pong()
{
    // GPIO 27 and 28 cant be used as input
    // The board freezes
    // Further information says 27 and 28 are reserved for external memory
    this->sound = new WavTrigger();
    this->sound->start();

    uint stepOffset = pio_add_program(pio0, &pulse_program);

    this->ball = new Ball();
    this->ball->init(18,19,21,20);
    this->ball->instance = this->ball;
    this->ball->_xStepper->setCurrentPosition(-BALL_WIDTH_HALF);
    this->ball->limitSwitchX = new Switch(26);
    this->ball->limitSwitchY = new Switch(22);

    this->ball->_xStepper->initStepPio(pio0,0,stepOffset);
    this->ball->_yStepper->initStepPio(pio0,1,stepOffset);

    Paddle *paddle0 = new Paddle();
    paddle0->initializeStepper(4,5);
    paddle0->initializeEncoder(1,0);
    paddle0->_stepper->setCurrentPosition(-BALL_WIDTH);
    paddle0->_stepper->initStepPio(pio0,2,stepOffset);
    paddle0->limitSwitch = new Switch(3);

    PongPlayer *player0 = new PongPlayer(paddle0, new Switch(2), new Switch(2));

    Paddle *paddle1 = new Paddle();
    paddle1->initializeStepper(10,11);
    paddle1->initializeEncoder(14,15);
    paddle1->_stepper->setCurrentPosition(-BALL_WIDTH);
    paddle1->_stepper->initStepPio(pio0,3,stepOffset);
    paddle1->limitSwitch = new Switch(12);

    PongPlayer *player1 = new PongPlayer(paddle1, new Switch(13), new Switch(13));

    Paddle::instances[0] = paddle0;
    Paddle::instances[1] = paddle1;

    this->players[0] = player0;
    this->players[1] = player1;
}

void Pong::calibrate()
{
    Paddle::calibrate();
    sleep_ms(1000);

    Paddle::centerAll();

    while(Paddle::isRunning())
    {
        Paddle::run();
        sleep_us(1);
    }

    sleep_ms(1000);

    this->ball->calibrate();
    sleep_ms(1000);

    this->ball->center();

    if(this->ball->isRunning())
    {
        this->ball->run();
        sleep_us(1);
    }

    sleep_ms(1000);

    this->calibrated = true;
    this->gameState = GameState::CENTER;
}

void Pong::center()
{
    score.resetScore();
    Paddle::instances[0]->_stepper->moveTo(PADDLE_CENTER);
    Paddle::instances[1]->_stepper->moveTo(PADDLE_CENTER);

    this->ball->center();

    this->gameState = GameState::CENTER_PROGRESS;
    return;
}

void Pong::centerProgress()
{
    
    if (Paddle::isRunning() || this->ball->isRunning())
    {   
        return;
    }

    this->gameState = GameState::MATCH_INIT;
    return;
}

void Pong::standBy()
{
    int clicker = -1;

    uint32_t clickedTime = time_us_32();

    if (players[0]->shootButtonR->isClicked()) {
        clicker = 0;
    } 
    else if (players[1]->shootButtonR->isClicked()) {
        clicker = 1;
    }

    if (clicker == -1) {
        return;
    }

    sleep_ms(10);

    while (players[clicker]->shootButtonR->isClicked()) {
        sleep_ms(10); 
    }

    uint32_t heldTime = (time_us_32() - clickedTime) / 1000;

    if (heldTime >= 1000) {
        this->gameState = GameState::CALIBRATION;
    } 
    else 
    {
        this->ball->setCurrentPosition(GAMEPLAY_AREA_X>>1,GAMEPLAY_AREA_Y>>1);
        Paddle::instances[0]->_stepper->setCurrentPosition(PADDLE_CENTER);
        Paddle::instances[1]->_stepper->setCurrentPosition(PADDLE_CENTER);

        this->sound->trackPlayPoly(4);
        sleep_ms(2000);

        this->gameState = GameState::CENTER;
    }

    digitalWrite(LED_BUILTIN, LOW);
    sleep_ms(1000);
    digitalWrite(LED_BUILTIN, HIGH); 
}

void Pong::run()
{
    switch (this->gameState)
    {
        case GameState::CALIBRATION:
            this->calibrate();
            return;
        case GameState::CENTER:
            this->center();
            return;
        case GameState::CENTER_PROGRESS:
            this->centerProgress();
            return;
        case GameState::MATCH_INIT:
            this->initMatch();
            return;
        case GameState::MATCH_INIT_PROGRESS:
            this->initMatchProgress();
            return;
        case GameState::MATCH_INIT_DONE:
            this->initMatchDone();
            return;
        case GameState::MATCH_SERVE:
            this->serveMatch();
            return;
        case GameState::SERVE_PROGRESS:
            this->serveProgress();
            return;
        case GameState::MATCH_RUN:
            this->runMatch();
            return;
        case GameState::BOUNCE_PROGRESS:
            this->bounceProgess();
            return;
        case GameState::HIT_PROGRESS:
            this->hitProgress();
            return;
        case GameState::MATCH_END:
            this->endMatch();
            return;
        case GameState::STAND_BY:
            this->standBy();
            return;
        case GameState::CENTER_STANDBY:
            this->centerStandBy();
            return;
        case GameState::CENTER_STANDBY_PROGRESS:
            this->centerStandByProgress();
            return;
        case GameState::ALIGN_BALL:
            this->alignBall();
            return;
        case GameState::ALIGN_BALL_PROGRESS:
            this->alignBallProgress();
            return;
        case GameState::ALIGN_BALL_END:
            this->alignBallEnd();
            return;
        case GameState::ALIGN_BALL_END_PROGRESS:
            this->alignBallEndProgress();
            return;
        default:
            return;
    }
}

void Pong::centerStandBy()
{
    score.resetScore();
    Paddle::instances[0]->_stepper->moveTo(PADDLE_CENTER);
    Paddle::instances[1]->_stepper->moveTo(PADDLE_CENTER);

    this->ball->center();

    this->gameState = GameState::CENTER_STANDBY_PROGRESS;
    return;
}

void Pong::centerStandByProgress()
{
    if (Paddle::isRunning() || this->ball->isRunning())
    {   
        return;
    }

    this->gameState = GameState::STAND_BY;
    return;
}

void Pong::alignBall()
{
    Paddle::resetAcceleration();
    Ball::instance->setposition(this->shooter==0 ? GAMEPLAY_AREA_X - BALL_OFFSET : BALL_OFFSET, Ball::instance->getY());
    this->gameState = GameState::ALIGN_BALL_PROGRESS;
    return;
}

void Pong::alignBallProgress()
{
    while(Ball::instance->isRunning())
    {
        sleep_us(1);
        return;
    }

    this->gameState = GameState::MATCH_INIT;
    return;
}

void Pong::alignBallEnd()
{
    Paddle::resetAcceleration();
    Ball::instance->setposition(this->shooter==0 ? GAMEPLAY_AREA_X - BALL_OFFSET : BALL_OFFSET, Ball::instance->getY());
    this->gameState = GameState::ALIGN_BALL_END_PROGRESS;
    return;
}

void Pong::alignBallEndProgress()
{
    while(Ball::instance->isRunning())
    {
        sleep_us(1);
        return;
    }

    this->shooter = Player::NOONE;
    this->gameState = GameState::CENTER_STANDBY;
    return;
}

void Pong::initMatch()
{
    if (this->lastWinner == Player::NOONE)
    {
        this->lastWinner = (Player)((time_us_32() & 1) ? 1 : 0);
        this->shooter = this->lastWinner;
    }

    if (this->shooter == Player::Player1)
    {
        this->ball->setposition(GAMEPLAY_AREA_X - BALL_OFFSET, (GAMEPLAY_AREA_Y >> 1) + players[this->shooter]->paddle->getCenterRelativePosition());
    }
    else
    {
        this->ball->setposition(BALL_OFFSET, (GAMEPLAY_AREA_Y >> 1) + players[this->shooter]->paddle->getCenterRelativePosition());
    }

    this->gameState = GameState::MATCH_INIT_PROGRESS;
}

void Pong::initMatchProgress()
{
    if (this->ball->isRunning())
    {
        return;
    }

    this->gameState = GameState::MATCH_INIT_DONE;
}

void Pong::initMatchDone()
{
    this->ball->resetSpeeds();

    players[this->shooter]->paddle->subscribe(ball->subscriber());

    Paddle::attachPaddles();

    this->gameState = GameState::MATCH_SERVE;
}

/// @brief Runs a serving step in the game, must be called in a loop
void Pong::serveMatch()
{
    if (players[this->shooter]->shootButtonR->isClicked())
    {
        Paddle::instances[(int)this->shooter]->unsubScribe();

        float modifier = this->shooter == Player::Player1 ?
            (float)map(this->players[this->shooter]->paddle->_stepper->speed(),-PADDLE_MAX_SPEED,PADDLE_MAX_SPEED,MIN_ANGLE_MUL,MAX_ANGLE_MUL):
            (float)map(this->players[this->shooter]->paddle->_stepper->speed(),-PADDLE_MAX_SPEED,PADDLE_MAX_SPEED,MAX_ANGLE_MUL,MIN_ANGLE_MUL);
        
            float angle = ((modifier * 5.f) + (this->shooter == Player::Player1 ? 180.f : 0.0f));

        this->ball->resetGameSpeed();
        this->ball->shootDeg(angle,false);
        this->sound->trackPlayPoly(2);
        this->gameState = GameState::SERVE_PROGRESS;
        return;
    }

    return;
}

void Pong::serveProgress()
{
    long x = this->ball->getX();

    if (x >= GAMEPLAY_AREA_X || x <= 0)
    {
        return;
    }
    
    this->gameState = GameState::MATCH_RUN;
}

void Pong::runMatch()
{
    long x = this->ball->getX();

    // POINT OR PADDLE HIT
    if (
        (this->shooter == Player::Player2 && x >= GAMEPLAY_AREA_X - BALL_SHOOT_OFFSET - this->ball->stepsToStopX()) || 
        (this->shooter == Player::Player1 && x <= BALL_SHOOT_OFFSET + this->ball->stepsToStopX())
    )
    {
        Player nextShooter = this->shooter == Player::Player1 ? Player::Player2 : Player::Player1;

        byte shot = this->players[(int)nextShooter]->paddle->tryShoot(this->ball);

        if (shot != 0)
        {
            this->ball->increaseSpeed();

            if (nextShooter == Player::Player2)
            {
                shot = map(shot, MIN_ANGLE, MAX_ANGLE, MAX_ANGLE, MIN_ANGLE);
            }

            this->pendingShotAngle = shot + (nextShooter == Player::Player1 ? 180.f : 0.0f);

            // Brake X onto the paddle contact line. The shot itself (and the
            // new Y command) is applied once X is there, so the predicted
            // contact point is the real one.
            long contactX = this->shooter == Player::Player2
                                ? GAMEPLAY_AREA_X - BALL_SHOOT_OFFSET
                                : BALL_SHOOT_OFFSET;

            this->ball->_xStepper->moveTo(contactX);

            this->shooter = nextShooter;
            this->sound->trackPlayPoly(2);
            this->wallBounceApplied = false;
            this->gameState = GameState::HIT_PROGRESS;
            return;
        }

        this->sound->trackPlayPoly(3);
        score.incrementScore(this->shooter);

        Paddle::detachPaddles();
        Paddle::instances[0]->unsubScribe();
        Paddle::instances[1]->unsubScribe();

        Paddle::quickStop();

        this->ball->resetSpeeds();

        if (score.checkForWinner())
        {
            sleep_ms(2000);

            score.resetScore();

            this->shooter = nextShooter;
            this->lastWinner = Player::NOONE;
            this->gameState = GameState::ALIGN_BALL_END;
            return;
        }
        
        sleep_ms(1000);
        this->shooter = nextShooter;
        this->gameState = GameState::ALIGN_BALL;
        return;
    }

    long y = this->ball->getY();

    // BOUNCE
    if (
        (y >= GAMEPLAY_AREA_Y || y <= 0) 
        // SINKING BALL CORENRS
        // && (
        //     (this->shooter == Player::Player2 && x < GAMEPLAY_AREA_X - BALL_SHOOT_OFFSET - this->ball->stepsToStopX())
        //     ||
        //     (this->shooter == Player::Player1 && x > BALL_SHOOT_OFFSET + this->ball->stepsToStopX())
        // )
    )
    {
        ball->bounce();
        this->sound->trackPlayPoly(1);
        this->gameState = GameState::BOUNCE_PROGRESS;
        return;
    }

    return;
}

void Pong::hitProgress()
{
    long y = this->ball->getY();
    long yTarget = this->ball->_yStepper->targetPosition();

    // Keep the ball bouncing while X brakes onto the contact line. The
    // target-position test makes this a one-shot per wall contact; the flag
    // guards the case where bounce() cannot move the Y target away from the
    // wall (e.g. a perfectly horizontal 90/270 degree bounce).
    bool atWall =
        (y >= GAMEPLAY_AREA_Y && yTarget >= (long)GAMEPLAY_AREA_Y) ||
        (y <= 0 && yTarget <= 0);

    if (!atWall)
    {
        this->wallBounceApplied = false;
    }
    else if (!this->wallBounceApplied)
    {
        this->wallBounceApplied = true;
        this->ball->bounce();
        this->sound->trackPlayPoly(1);
    }

    // Once X is at rest on the contact line, apply the shot.
    if (this->ball->_xStepper->isRunning())
    {
        return;
    }

    this->ball->shootDeg(this->pendingShotAngle, false);
    this->gameState = GameState::SERVE_PROGRESS;
}

void Pong::endMatch()
{
    sleep_ms(1000);
    this->ball->center();

    this->gameState = GameState::CENTER_PROGRESS;
}

void Pong::bounceProgess()
{
    long y = this->ball->getY();

    if (y >= GAMEPLAY_AREA_Y || y <= 0)
    {
        return;
    }

    this->gameState = GameState::MATCH_RUN;
}