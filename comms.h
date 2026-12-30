int readResponse(NetworkClient *client)
{
    unsigned long timeout = millis();
    while (client->available() == 0)
    {
        if (millis() - timeout > 5000)
        {
            D_println(">>> Client Timeout !");
            client->stop();
            return -1;
        }
    }
    int charsReturned = client->available();
    // Read all the lines of the reply from server and print them to Serial
    int ok = -1;
    while (client->available())
    {
        String line = client->readStringUntil('\r');
        // Look for OK
        ok = line.indexOf("200 OK");
        // Serial.print(line);
        if (ok > 0)
        {
            client->flush();
            break;
        }
    }
    return ok;
}

void sendResults()
{
    if (D_Serial)
        D_println("Sending results: " + String(cache.resultsCacheCnt));
    WiFi.setTxPower(WIFI_POWER_7dBm);
    WiFi.begin(ssid, password);
    int maxWait = 5000; // max wait for connection of 5seconds
    while (WiFi.status() != WL_CONNECTED && maxWait > 0)
    {
        delay(200);
        maxWait -= 200;
        D_print(WiFi.status());
    }
    if (WiFi.status() == WL_CONNECTED)
    {
        if (D_Serial)
        {
            D_println("");
            D_println("WiFi connected");
            D_println("IP address: ");
            D_println(WiFi.localIP());
        }

        NetworkClient client;
        // String footer = String(" HTTP/1.1\r\n") + "Host: " + String(host) + "\r\n" + "Connection: close\r\n\r\n";
        String footer = String(" HTTP/1.1\r\n");
        int msgsSent = 0;
        int retVal = 0;
        for (int i = 0; i < cache.resultsCacheCnt && retVal >= 0; i++)
        {
            if (client.connect(host, httpPort))
            {
                unsigned long now = cache.activeTimeMs + millis();
                long delta = now - cache.resultsTimestamp[i];
                if (delta < 0)
                {
                    // time has rolled over - just use the sampleTime
                    delta = now;
                }
                if (D_Serial)
                    D_println("Sample: " + String(i) + " Time: " + String(cache.resultsTimestamp[i]) + " Delta: " + String(delta));
                client.println("GET /airqual?&delta=" + String(delta) + String(cache.resultsCache[i]) + footer);
                client.println();
                retVal = readResponse(&client);
                if (retVal < 0)
                {
                    // Message failed to be send - stop sending
                    break;
                }
                else
                {
                    msgsSent++;
                }
                client.stop();
            }
        }
        if (msgsSent == cache.resultsCacheCnt)
        {
            cache.resultsCacheCnt = 0;
            cache.lastCacheCnt = 0;
        }
        else if (msgsSent > 0)
        {
            // Some havent been sent - shuffle down to send later
            int numToShuffle = cache.resultsCacheCnt - msgsSent;
            for (int i = 0; i < numToShuffle; i++)
            {
                for (int j = 0; j < RESULTS_LEN; j++)
                {
                    cache.resultsCache[i][j] = cache.resultsCache[msgsSent + i][j];
                }
            }
            cache.resultsCacheCnt = numToShuffle;
            cache.lastCacheCnt = numToShuffle - 1;
        }
        WiFi.disconnect(true);
    }
    else
    {
        if (D_Serial)
        {
            D_println("");
            D_println("WiFi failed to connect in time");
        }
    }
}
