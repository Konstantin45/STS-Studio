"""Numerical excerpts adapted from ServoProject by Adam B?ckstr?m, CC BY 3.0 US.
See ATTRIBUTION.md for upstream revisions, modifications and file mapping.
"""
import math
import random
import warnings

import numpy as np

try:
    from numpy.exceptions import RankWarning
except ImportError:
    from numpy import RankWarning


def median(vec):
    if len(vec) == 0:
        return math.nan
    sortedVec = sorted(list(vec))
    i = len(vec)//2-1
    if len(vec) % 2 == 1:
        return sortedVec[i]
    return sum(sortedVec[i:i+2])/2

def meanIgnoringNan(x):
    skipNan = [v for v in x if not math.isnan(v)]
    return np.mean(skipNan)

def calcSpikeResistantAvarage(vec, excluded=0.33):
    if len(vec) == 0:
        return math.nan
    vec = sorted(vec)
    excludeIndex = int(len(vec) * excluded)
    if excludeIndex > 0:
        vec = vec[excludeIndex - 1:-excludeIndex]
    return sum(vec) / len(vec)

def fftFilter(tt, yy, freqCut=math.inf, minFreqCut=0, upSampleTt=None):
    mean = meanIgnoringNan(yy)
    yy = [mean if math.isnan(v) else v for v in yy]
    tt = np.array(tt)
    yy = np.array(yy)

    l = len(tt)
    ff = np.fft.fftfreq(l, (tt[1]-tt[0]))   # assume uniform spacing
    fyy = np.fft.fft(yy)

    for i, f in enumerate(ff):
        if abs(f) > freqCut:
            fyy[i] = 0.0
        elif abs(f) < minFreqCut:
            fyy[i] = 0.0

    if upSampleTt is None:
        return np.real(np.fft.ifft(fyy))

    def symbolicRepOfTtToYy(tt):
        #x[n] = 1/N * sum{k=0 to N-1} X[k] * exp(j * 2*pi * k * n / N)

        yy = tt * 0
        for f, fy in zip(ff, fyy):
            yy = yy + 1 / l * fy * np.exp(2j * math.pi * f * tt)

        return yy

    return np.real(symbolicRepOfTtToYy(upSampleTt))

def sign(v):
    if v >= 0:
        return 1.0
    return -1.0

class PiecewiseLinearFunction:
    def __init__(self, xList, yList):
        xList = list(xList)
        yList = list(yList)

        if len(xList) != len(yList):
            raise Exception('x and y list not same length')
        if len(xList) < 2:
            raise Exception('x list is too short')

        if sorted(xList) != xList:
            raise Exception('x list is not sorted')

        sortedY = sorted(yList)
        self.monotoneFunction = sortedY in (yList, yList[::-1])

        self.xList = xList
        self.yList = yList

    @staticmethod
    def _findIndex(l, v):
        for i, d in enumerate(l):
            if v < d:
                return i - 1
        return len(l) - 1

    @staticmethod
    def _calcInterpolation(inputList, outputList, inputValue):
        i = PiecewiseLinearFunction._findIndex(inputList, inputValue)
        i = max(i, 0)
        i = min(i, len(inputList) - 2)
        x0 = inputList[i]
        x1 = inputList[i + 1]

        y0 = outputList[i]
        y1 = outputList[i + 1]

        t = (inputValue - x0) / (x1 - x0) if x1 != x0 else 0.5

        return (y1 - y0) * t + y0

    def getX(self, y, takeLowest=False):
        if not self.monotoneFunction and not takeLowest:
            raise Exception('not a monotone function')
        return PiecewiseLinearFunction._calcInterpolation(self.yList, self.xList, y)

    def getY(self, x):
        return PiecewiseLinearFunction._calcInterpolation(self.xList, self.yList, x)

class OutputEncoderCalibrationGenerator:
    def __init__(self, data, wrapAround, unitsPerRev):
        # pylint: disable=too-many-locals, too-many-branches, too-many-statements
        unitsPerRev = abs(unitsPerRev)
        data[:, 1] = data[:, 1] * 4096 / unitsPerRev
        data[:, 2] = data[:, 2] * 4096 / unitsPerRev
        self.data = data

        minPos = min(self.data[:, 1])
        maxPos = max(self.data[:, 1])

        self.posRes = 4

        posListSize = int(4096 / self.posRes)
        if not wrapAround:
            posListSize += 1

        posList = []
        for i in range(0, posListSize):
            posList.append([])

        lastPos = int(round((self.data[0, 1] % 4096) / self.posRes))
        inSequence = []
        for d in self.data:
            if d[0] < 1.0:
                continue
            if d[1] != maxPos and d[1] != minPos:
                pos = int(round((d[1] % 4096) / self.posRes))
                if pos == posListSize:
                    pos = posListSize - 1

                if lastPos == pos:
                    inSequence.append(d[2])
                elif len(inSequence) > 0:
                    posList[lastPos].append([sum(inSequence), len(inSequence)])
                    inSequence = []
                lastPos = pos

        self.meanList = []
        for d in posList:
            if len(d) < 2:
                self.meanList.append(None)
            else:
                d.sort(key=lambda dd: -dd[1])
                listOfMeans = [dd[0] / dd[1] for dd in d]
                mean = sum(listOfMeans) / len(listOfMeans)
                eps = 1.0
                underMean = [dd for dd in listOfMeans if dd < mean - eps]
                overMean = [dd for dd in listOfMeans if dd > mean + eps]
                l = min(len(underMean), len(overMean))
                if l == 0:
                    self.meanList.append(None)
                else:
                    self.meanList.append((sum(underMean[0:l]) + sum(overMean[0:l])) / (2 * l))

        self.measuredBinCount = sum(value is not None for value in self.meanList)
        if wrapAround and not self.measuredBinCount:
            raise ValueError('No angle bins contain separated samples from both passes')
        i = 0
        if wrapAround:
            while self.meanList[i - 1] is None:
                i -= 1

        noneSegList = []
        end = i + len(self.meanList)
        while True:
            noneSeg = []
            while self.meanList[i] is not None:
                i += 1
                if i == end:
                    break
            if i == end:
                break
            while self.meanList[i] is None:
                noneSeg.append(i)
                i += 1
                if i == end:
                    break
            noneSegList.append(noneSeg)
            if i == end:
                break

        if len(noneSegList) == 1 and len(noneSegList[0]) == len(self.meanList):
            return

        for d1 in noneSegList:
            for d2 in d1:
                t = (d2 - (d1[0] - 1)) / ((d1[-1] + 1) - (d1[0] - 1))
                if not wrapAround and d1[0] - 1 < 0:
                    a = self.meanList[d1[-1] + 1]
                else:
                    a = self.meanList[d1[0] - 1]
                if not wrapAround and d1[-1] + 1 == len(self.meanList):
                    b = self.meanList[d1[0] - 1]
                else:
                    b = self.meanList[d1[-1] + 1]

                self.meanList[d2] = (b - a) * t + a

        if wrapAround:
            self.meanList.append(self.meanList[0])

        self.meanList = np.array(self.meanList)
        self.data[:, 2] -= np.mean(self.meanList)
        self.meanList -= np.mean(self.meanList)


class CoggingTorqueCalibrationGenerator:
    def __init__(self, data, configFileAsString='', configClassName='', *, posRes=32):
        # pylint: disable=too-many-locals, too-many-statements
        self.data = data

        self.positions = np.array(data[:, 3])
        self.forces = np.array(data[:,2])

        self.posRes = int(round(posRes))

        samplesList = []
        for i in range (0, 2048//self.posRes):
            samplesList.append([])

        for d in zip(self.positions, self.forces):
            i = int(round(d[0] / self.posRes)) % len(samplesList)
            samplesList[i].append(d[1])

        self.samplesList = [sorted(samples) for samples in samplesList]
        lowCogging = [samples[len(samples)//8:len(samples)*3//8] for samples in self.samplesList]
        highCogging = [samples[-len(samples)*3//8:-len(samples)//8] for samples in self.samplesList]

        def combineLists(listOfLists):
            out = []
            for l in listOfLists:
                out += l

            return out

        lowAvg = np.mean(combineLists(lowCogging))
        highAvg = np.mean(combineLists(highCogging))

        lowCoggingZeroMean = [[v - lowAvg for v in samples] for samples in lowCogging]
        highCoggingZeroMean = [[v - highAvg for v in samples] for samples in highCogging]

        coggingData = [(i * self.posRes,
                    (lowSamp, highSamp) if np.mean(lowSamp+highSamp) >= 0.0 else (highSamp, lowSamp))
            for i, (lowSamp, highSamp) in
                enumerate(zip(lowCoggingZeroMean, highCoggingZeroMean))]

        x = [p for p, _ in coggingData]
        outputX = np.arange(0, 2048, 4)
        ff = np.fft.fftfreq(len(x), (x[1]-x[0]))

        y = np.array([calcSpikeResistantAvarage(l, excluded=0.25) for _, (l, _) in coggingData])
        self.lowCoggingFiltered = fftFilter(x, y, max(ff), upSampleTt=outputX) + lowAvg

        y = np.array([calcSpikeResistantAvarage(l, excluded=0.25) for _, (_, l) in coggingData])
        self.highCoggingFiltered = fftFilter(x, y, max(ff), upSampleTt=outputX) + highAvg

        self.cogging = (self.lowCoggingFiltered + self.highCoggingFiltered) / 2


        self.lowFriction = [self.cogging[i*(self.posRes//4)] - np.array(s) for i, s in enumerate(lowCogging)]
        self.highFriction = [np.array(s) - self.cogging[i*(self.posRes//4)] for i, s in enumerate(highCogging)]

        y = np.array([calcSpikeResistantAvarage(list(ls) + list(hs), excluded=0.25)
                for ls, hs in zip(self.lowFriction, self.highFriction)])
        self.friction = fftFilter(x, y, max(ff), upSampleTt=outputX)
        self.reducedFriction = [v * 0.80 for v in self.friction]



def wrapAroundSegment(data, i, window):
    l = len(data)
    segStart = int(round(i - window / 2))
    segEnd = int(round(i + window / 2 + 1))
    seg = list(data[min(l, segStart+l):])
    seg += list(data[max(0, segStart):min(l, segEnd)])
    seg += list(data[0:max(0, segEnd-l)])

    return seg

class OpticalEncoderDataVectorGenerator:
    def __init__(self, data, *, seed=0,
            constVelIndex=10000, fftFilterLevel = 4, shouldAbort=None, updateProgress=None):
        # pylint: disable=too-many-locals, too-many-branches, too-many-statements, too-many-arguments

        rng = random.Random(seed)
        self.data = data[:, 0:3]
        self.constVelIndex = constVelIndex

        self.shouldAbort = shouldAbort
        if self.shouldAbort is None:
            self.shouldAbort = lambda: False

        self.updateProgress = updateProgress
        if self.updateProgress is None:
            self.updateProgress = lambda _ : None

        def removeSensorTrends(vec, trendLength=2000):
            def getAvgMinMax(vec, p):
                temp = sorted(vec)
                l = max(1, int(len(temp) * p))
                return np.mean(temp[0:l]), np.mean(temp[-l:])
            xMin = []
            xMax = []
            avgMin = []
            avgMax = []
            segNr = len(vec) // trendLength
            for i in range(self.constVelIndex // trendLength + 1, segNr):
                l = len(vec) // segNr
                minVal, maxVal = getAvgMinMax(vec[i*l:(i+1)*l], 0.01)
                halfMinVal, halfMaxVal = getAvgMinMax(vec[i*l:int((i+0.5)*l)], 0.01)
                xMin.append((i+1)*l if halfMinVal > minVal else i*l)
                xMax.append((i+1)*l if halfMaxVal < maxVal else i*l)
                avgMin.append(minVal)
                avgMax.append(maxVal)

            minFun = PiecewiseLinearFunction(xMin, avgMin)
            maxFun = PiecewiseLinearFunction(xMax, avgMax)
            minRef = minFun.getY(0)
            maxRef = maxFun.getY(0)
            refDiff = maxRef - minRef

            def rescale(i, val):
                minVal = minFun.getY(i)
                maxVal = maxFun.getY(i)
                valDiff = maxVal - minVal
                return refDiff / valDiff * (val - maxVal) + maxRef

            return np.array([rescale(i, v) for i, v in enumerate(vec)])

        self.data[constVelIndex:, 1] = removeSensorTrends(self.data[constVelIndex:, 1], trendLength=4000)
        self.data[constVelIndex:, 2] = removeSensorTrends(self.data[constVelIndex:, 2], trendLength=4000)

        self.updateProgress(0.02)

        def detectInvertedRotation(data):
            a0 = data[0, 1]
            b0 = data[0, 2]
            armed = 0
            startOfFirstRotation = None
            endOfFirstRotation = None
            meanCost = sum(((d[0] - a0)**2 + (d[1] -b0)**2 for d in data[:, 1:3])) / len(data)

            for i, d in enumerate(data[:, 1:3]):
                c = (d[0] - a0)**2 + (d[1] -b0)**2

                if startOfFirstRotation is None:
                    if c > meanCost:
                        startOfFirstRotation = i
                elif endOfFirstRotation is None:
                    if armed == 0:
                        if c > meanCost * 1.5:
                            armed = 1
                    elif armed == 1:
                        if c < meanCost * 0.5:
                            armed = 2
                    else:
                        if c > meanCost:
                            endOfFirstRotation = i
                            break

            if startOfFirstRotation is None or endOfFirstRotation is None:
                raise Exception('No movement detected')

            startIndex = startOfFirstRotation

            firstRotationData = data[startIndex:endOfFirstRotation]

            temp = [d[1] for d in firstRotationData]
            minAIndex = temp.index(min(temp))
            temp = [d[2] for d in firstRotationData]
            maxBIndex = temp.index(max(temp))

            l = len(firstRotationData)
            inverted = ((maxBIndex - minAIndex + l/2) % l - l/2) < 0
            return inverted

        invertedDir = detectInvertedRotation(self.data[0:constVelIndex])

        self.updateProgress(0.05)

        def filterOutStationarySegments(data):
            def calcCov(a1, b1, a0, b0):
                return (a1 - a0)**2 + (b1 - b0)**2

            filteredData = []
            filterSeg = []
            for d in data:
                if len(filterSeg) < 10:
                    filterSeg.append(d)
                else:
                    s = filterSeg[0]
                    cov = sum((calcCov(d[1], d[2], s[1], s[2]) for d in filterSeg[1:]))

                    if cov > 10000:
                        filteredData += filterSeg

                    filterSeg = []
            return filteredData

        self.nonStationaryData = filterOutStationarySegments(self.data[constVelIndex:])

        self.updateProgress(0.1)

        def getMinMaxDiff(vec):
            minVal = min(vec)
            maxVal = max(vec)
            return maxVal - minVal

        startSortFromChA = (
                getMinMaxDiff([d[1] for d in self.nonStationaryData]) >=
                getMinMaxDiff([d[2] for d in self.nonStationaryData]))

        self.fullLengthAVector, self.fullLengthBVector = self.genVec(self.nonStationaryData, cutRatio=0.25,
                startSortFromChA=startSortFromChA)

        halfLengthAVectors = []
        halfLengthBVectors = []
        nrOfHalfLengthVecs = 128
        for i in range(0, nrOfHalfLengthVecs):
            if self.shouldAbort():
                return
            halfLengthAVector, halfLengthBVector = self.genVec(
                    [d0 if rng.random() < 0.5 else d1 for d0, d1 in
                        zip(self.nonStationaryData[1::2], self.nonStationaryData[0::2])],
                    cutRatio=0.25 if i == 0 else 0.25 + 0.04 * (2.0 * rng.random() - 1.0),
                    startSortFromChA=startSortFromChA
                )

            halfLengthAVectors.append(halfLengthAVector)
            halfLengthBVectors.append(halfLengthBVector)

            self.updateProgress(0.1 + 0.5 * (i+1) / nrOfHalfLengthVecs)

        if invertedDir:
            self.fullLengthAVector = self.fullLengthAVector[::-1]
            self.fullLengthBVector = self.fullLengthBVector[::-1]
            for i, _ in enumerate(halfLengthAVectors):
                halfLengthAVectors[i] = halfLengthAVectors[i][::-1]
                halfLengthBVectors[i] = halfLengthBVectors[i][::-1]

        def shringkVectorByMean(vec, outputSize, meanWindow):
            step = len(vec) / outputSize
            return [np.mean(wrapAroundSegment(vec, i*step, meanWindow*step))
                    for i in range(0, outputSize)]

        def fftFilterVector(vec, coorseSize, outputSize):
            vecCoorse = [vec[int(i * len(vec)/coorseSize)] for i in range(0, coorseSize)]

            x = [(i+0.0) * outputSize/len(vecCoorse) for i, _ in enumerate(vecCoorse)]
            outputX = np.arange(0, outputSize)

            out = fftFilter(x, vecCoorse, upSampleTt=outputX)

            return list(out)

        outputSize = 2048
        coorseSize = outputSize//fftFilterLevel
        aVecTemp = shringkVectorByMean(self.fullLengthAVector, outputSize, outputSize//coorseSize)
        bVecTemp = shringkVectorByMean(self.fullLengthBVector, outputSize, outputSize//coorseSize)
        self.aVecFromFullLength = fftFilterVector(aVecTemp, coorseSize, outputSize)
        self.bVecFromFullLength = fftFilterVector(bVecTemp, coorseSize, outputSize)

        def getShift(aVec, bVec, refAVec, refBVec):
            calibrationData = (aVec, bVec)

            posDiffs = [
                (i - OpticalEncoderDataVectorGenerator.calculatePosition(
                    refAVec[i], refBVec[i], calibrationData)[0] + len(aVec)/2)%len(aVec) - len(aVec)/2
                for i in range(0, len(aVec), 16)]

            shift = int(round(sum(posDiffs) / len(posDiffs)))
            return shift

        def shiftVec(vec, shift):
            temp = list(vec)
            return temp[-shift:] + temp[0:-shift]

        self.listOfAVecFromHalfOfData = []
        self.listOfBVecFromHalfOfData = []
        for i, (aVec, bVec) in enumerate(zip(halfLengthAVectors, halfLengthBVectors)):
            if self.shouldAbort():
                return

            aVecOutputSize = shringkVectorByMean(aVec, outputSize, outputSize//coorseSize)
            bVecOutputSize = shringkVectorByMean(bVec, outputSize, outputSize//coorseSize)

            if not i == 0:
                bestFittShift = getShift(aVecOutputSize, bVecOutputSize,
                        self.listOfAVecFromHalfOfData[0], self.listOfBVecFromHalfOfData[0])

                aVecOutputSize = shiftVec(aVecOutputSize, bestFittShift)
                bVecOutputSize = shiftVec(bVecOutputSize, bestFittShift)

            self.listOfAVecFromHalfOfData.append(aVecOutputSize)
            self.listOfBVecFromHalfOfData.append(bVecOutputSize)

            self.updateProgress(0.6 + 0.4 * (i+1) / nrOfHalfLengthVecs)


        def elementMean(vecs):
            out = np.array(vecs[0])
            for d in vecs[1:]:
                out += np.array(d)

            out /= len(vecs)
            return list(out)

        meanAVec = elementMean(self.listOfAVecFromHalfOfData)
        meanBVec = elementMean(self.listOfBVecFromHalfOfData)
        self.aVec = fftFilterVector(meanAVec, coorseSize, outputSize)
        self.bVec = fftFilterVector(meanBVec, coorseSize, outputSize)


    def genVec(self, data, *, cutRatio, startSortFromChA):
        # pylint: disable=too-many-locals
        data = data[:]
        if startSortFromChA:
            dataSumDiff = [(d[0], d[1], d[2]) for d in data]

        else:
            dataSumDiff = [(d[0], d[2], d[1]) for d in data]

        sortedDataByA = sorted(dataSumDiff, key=lambda d: d[1])

        self.sortedDataByA = sortedDataByA

        cutI = int(round(len(sortedDataByA) * cutRatio))

        def getAvarageLinearTrend(data, averagingSize):
            temp = data[0:averagingSize]
            mean0 = sum(temp) / len(temp)
            temp = data[-averagingSize:]
            mean1 = sum(temp) / len(temp)

            mean = (mean0 + mean1) / 2
            meanK = (mean1 - mean0) / (len(data) - averagingSize)
            meanM = mean - meanK * (len(data) - averagingSize) / 2

            return lambda i: meanM + meanK * i

        dataMinMaxB = sortedDataByA[cutI:-cutI]
        meanB = getAvarageLinearTrend([b for _, _, b in dataMinMaxB], len(dataMinMaxB) // 10)
        dataMinB = [d for i, d in enumerate(dataMinMaxB) if d[2] < meanB(i)]
        dataMaxB = [d for i, d in enumerate(dataMinMaxB) if d[2] >= meanB(i)]

        dataMinMaxA = sortedDataByA[0:cutI] + sortedDataByA[-cutI:]
        dataMinMaxA = sorted(dataMinMaxA, key=lambda d: d[2])
        meanA = sum((a for _, a, _ in dataMinMaxA)) / len(dataMinMaxA)
        dataMinA = [d for d in dataMinMaxA if d[1] < meanA]
        dataMaxA = [d for d in dataMinMaxA if d[1] >= meanA]

        self.dataMinMaxA = dataMinMaxA
        self.dataMinMaxB = dataMinMaxB

        subDataLengths = []
        dataSumDiff = dataMinA
        subDataLengths.append(len(dataSumDiff))
        dataSumDiff += dataMaxB
        subDataLengths.append(len(dataSumDiff))
        dataSumDiff += dataMaxA[::-1]
        subDataLengths.append(len(dataSumDiff))
        dataSumDiff += dataMinB[::-1]
        subDataLengths.append(len(dataSumDiff))

        if startSortFromChA:
            data = [(d[0], d[1], d[2]) for d in dataSumDiff]
        else:
            data = [(d[0], d[2], d[1]) for d in dataSumDiff[::-1]]

        aVec = [a for _, a, _ in data]
        bVec = [b for _, _, b in data]

        return (aVec, bVec)

    @staticmethod
    def calculatePosition(ca, cb, calibrationData):
        # pylint: disable=too-many-locals, too-many-statements
        aVec, bVec = calibrationData
        vecSize = len(aVec)

        def calcWrapAroundIndex(i):
            return i % vecSize

        def calcCost(i, a, b, aVec, bVec):
            tempA = aVec[i] - a
            tempA = tempA * tempA

            tempB = bVec[i] - b
            tempB = tempB * tempB

            return tempA + tempB

        sensor1Value = ca
        sensor2Value = cb

        stepSize = vecSize // 5

        bestI = 0
        bestCost = calcCost(calcWrapAroundIndex(bestI), sensor1Value, sensor2Value, aVec, bVec)

        i = bestI + stepSize
        while i < vecSize:
            cost = calcCost(calcWrapAroundIndex(i), sensor1Value, sensor2Value, aVec, bVec)

            if cost < bestCost:
                bestI = i
                bestCost = cost

            i += stepSize

        bestI = calcWrapAroundIndex(bestI)

        checkDir = 1

        while stepSize != 1:
            i = bestI

            stepSize = int((stepSize + 1) / 2)

            i = calcWrapAroundIndex(i + stepSize * checkDir)

            cost = calcCost(i, sensor1Value, sensor2Value, aVec, bVec)

            if cost < bestCost:
                bestI = i
                bestCost = cost

                checkDir *= -1

                continue

            i = calcWrapAroundIndex(i - 2 * stepSize * checkDir)

            cost = calcCost(i, sensor1Value, sensor2Value, aVec, bVec)

            if cost < bestCost:
                bestI = i
                bestCost = cost

        return (bestI, bestCost)


def discToContA(a, dt):
    #discreteA = math.exp(-contineusA * dt) =>
    return -math.log(a) / dt

def discToContB(a, b, dt):
    #discreteB = contineusB * (1.0 - discreteA) / contineusA =>
    return b * discToContA(a, dt) / (1.0 - a)

def highPassFilter(v, a):
    v = np.array(v)
    out = 0 * v + v[0]
    for i in range(0, len(v) - 1):
        out[i + 1] = a * out[i] + a * (v[i + 1] - v[i])
    return out

def lowPassFilter(v, a):
    v = np.array(v)
    out = 0 * v + v[0]
    for i in range(0, len(v) - 1):
        out[i + 1] = a * out[i] + (1.0 - a) * v[i + 1]
    return out

def calcMedian(vec):
    vec = sorted(vec)
    out = vec[len(vec) // 2 - 1]
    if len(vec) % 2 == 0:
        out += vec[len(vec) // 2]
        out = out / 2
    return out

def fitPolynome(x, y, degree):
    p = np.polyfit(x, y, degree)
    return p

def renderPolynome(x, p):
    y = np.polyval(p, x)
    return y

def getMinPolynomeRepFrom(xList, p):
    t = [v / (len(p) - 1) for v in range(0, len(p))]
    sparceX = sorted(xList)
    sparceX = [sparceX[0] + (sparceX[-1] - sparceX[0]) * v for v in t]
    out = [renderPolynome(x, p) for x in sparceX]
    return (sparceX, out)

def getPolynomeFrom(polynomeRep):
    return fitPolynome(polynomeRep[0], polynomeRep[1], len(polynomeRep[1]) - 1)

def findPwmChangeDelay(pwmData):
    lastPwm = pwmData[2]
    constPwmSamples = []
    nrOfConstPwm = 0
    for pwm in pwmData:
        if lastPwm == pwm:
            nrOfConstPwm += 1
        else:
            constPwmSamples.append(nrOfConstPwm)
            nrOfConstPwm = 0
        lastPwm = pwm

    constPwmSamples = sorted(constPwmSamples)
    return constPwmSamples[len(constPwmSamples) // 20]

def calcVelFromPos(posData, timeData, dStep):
    velData = np.array([0.0 for _ in range(0, len(posData))])
    for i, _ in enumerate(zip(posData[dStep:], posData[0:-dStep])):
        velData[i + dStep] = (posData[i+dStep] - posData[i]) / (timeData[i+dStep] - timeData[i])

    return velData

def calcParamsAndPwmLists(pwmData, velData, dStep, calcPhiAndY, *, nrOfPwmAmpsToCombine=1,
        skipSampleIf=lambda d: False):
    # pylint: disable=too-many-locals, too-many-statements, too-many-arguments
    index = -1
    tempPwmList = []
    phi2SumList = []
    yPhiSumList = []
    phiSumList = []
    ySumList = []
    nrOfSumList = []

    pltVec = []

    lastPwm = math.nan
    for i, d in enumerate(zip(velData[dStep:], velData[0:-dStep], pwmData[0:-dStep])):
        pwmSlice = pwmData[max(i - dStep - 1, 0):i + dStep]
        constPwm = all(pwmSlice[0] == d for d in pwmSlice[1:])
        constPwm = constPwm and not math.isnan(pwmSlice[0])
        if constPwm and all(math.isfinite(value) for value in d) and not skipSampleIf(d):
            if abs(lastPwm) != abs(d[2]):
                index += 1
                tempPwmList.append(abs(d[2]))
            lastPwm = d[2]

            pltVec.append(d[0])

            phi, y = calcPhiAndY(d)

            phi2 = phi * np.transpose(phi)
            yPhi = y * phi
            if index == len(nrOfSumList):
                phi2SumList.append(phi2)
                yPhiSumList.append(yPhi)
                phiSumList.append(phi)
                ySumList.append(y)
                nrOfSumList.append(1)
            else:
                phi2SumList[index] += phi2
                yPhiSumList[index] += yPhi
                phiSumList[index] += phi
                ySumList[index] += y
                nrOfSumList[index] += 1

    def sumAdjacent(l, nr):
        out = []
        for i in range(0, len(l) - nr + 1):
            out.append(sum(l[i:i + nr]))
        return out

    def avarageAdjacent(l, nr):
        return [v / nr for v in sumAdjacent(l, nr)]

    if nrOfPwmAmpsToCombine <= 0:
        nrOfPwmAmpsToCombine = len(phi2SumList)

    phi2SumList = sumAdjacent(phi2SumList, nrOfPwmAmpsToCombine)
    yPhiSumList = sumAdjacent(yPhiSumList, nrOfPwmAmpsToCombine)
    phiSumList = sumAdjacent(phiSumList, nrOfPwmAmpsToCombine)
    ySumList = sumAdjacent(ySumList, nrOfPwmAmpsToCombine)
    nrOfSumList = sumAdjacent(nrOfSumList, nrOfPwmAmpsToCombine)
    tempPwmList = avarageAdjacent(tempPwmList, nrOfPwmAmpsToCombine)

    phiCovList = []
    yPhiCovList = []
    for phi2Sum, yPhiSum, phiSum, ySum, nr in zip(phi2SumList, yPhiSumList, phiSumList, ySumList, nrOfSumList):
        phiCovList.append(phi2Sum * nr - phiSum * np.transpose(phiSum))
        yPhiCovList.append(yPhiSum * nr - phiSum * np.transpose(ySum))

    pwmList = []
    paramsList = []

    for d in zip(phiCovList, yPhiCovList, tempPwmList, nrOfSumList):
        try:
            if d[3] < 50:
                continue
            params = np.linalg.solve(d[0], d[1])
            pwmList.append(d[2])
            paramsList.append(params)
        except Exception:
            pass

    return (pwmList, paramsList)

class MotorFitRejected(ValueError):
    """The observed poles cannot represent the requested real first-order model."""
    def __init__(self, invalid_poles):
        self.invalid_poles = invalid_poles
        details = ", ".join(f"PWM {x['pwm']:g} (a={x['pole']:.4g})" if x['pole'] is not None
                            else f"PWM {x['pwm']:g} (non-finite a)" for x in invalid_poles)
        super().__init__(f"The first-order motor model requires a finite positive discrete pole at every fitted level. {details}.")


class SystemIdentificationObject:
    # pylint: disable=too-many-instance-attributes
    def __init__(self, data, *, additionalData=None, recordingGroups=None, ad=None, bd=None, friction=None, pwmOffset=None, dt=None,
                shouldAbort=lambda:False, updateProgress=lambda v:None):
        # pylint: disable=too-many-locals, too-many-statements, too-many-arguments

        if additionalData is None:
            additionalData = []

        if len(data) == 0 and len(additionalData) == 0:
            self.dt = dt
            self.velData = np.array([[0], [0]])
            self.pwmData = np.array([[0], [0]])

            self.servoModelParameters = np.array([ad, bd, friction, pwmOffset])
            return

        def extractDataVectors(data):
            dt = np.mean(data[1:, 0] - data[0:-1, 0])
            t = np.array(data[:, 0])
            wallTime = np.array(data[:, 3])
            posData = data[:, 1]
            pwmData = np.array(data[:, 2])

            dtError = wallTime - t
            x = np.arange(0, len(dtError))
            dtErrorPoly = np.polyfit(x, dtError, 4)
            dtError -= np.polyval(dtErrorPoly, x)
            outOfDtSync = [abs(d / dt) >= 0.5 for d in dtError]

            dStep = 2

            for i, d in enumerate(outOfDtSync):
                if d:
                    pwmData[i] = math.nan
                    if i != 0:
                        pwmData[i - 1] = math.nan
                    if i != len(pwmData) - 1:
                        pwmData[i + 1] = math.nan

            velData = calcVelFromPos(posData, wallTime, dStep)
            velData = velData[dStep:]
            pwmData = pwmData[dStep:]

            return (dt, dStep, dtError, pwmData, velData)

        def extractParametersVsPwm(dt, dStep, pwmData, velData):
            dt = dt * dStep

            def calcPhiAndY(d):
                phi = np.array([[d[1]], [d[2]]])
                y = d[0]

                return (phi, y)

            pwmList, paramsList = calcParamsAndPwmLists(
                    pwmData, velData, dStep, calcPhiAndY,
                    # STS groups contain independent blocks at the same
                    # measured duty. A released prelude establishes rest and
                    # contributes no driven gain. Counting it as a new level
                    # would split the same amplitude into two regressions.
                    nrOfPwmAmpsToCombine=1, skipSampleIf=
                    lambda d: (recordingGroups is not None and d[2] == 0) or sign(d[2]) != sign(d[1])
                    )

            pwmList = pwmList[::-1]
            aList = [d[0, 0] for d in paramsList[::-1]]
            bList = [d[1, 0] for d in paramsList[::-1]]

            return pwmList, aList, bList, dt

        tempListForSorting = []
        invalid_poles = []
        self.dtError = []

        dataLists = []
        if len(additionalData) != 0:
            dataLists += additionalData[1:] + [additionalData[0]]
        dataLists += [data]
        groups = recordingGroups if recordingGroups is not None else [[d] for d in dataLists]
        for group in groups:
            if not group or len(group[0]) == 0:
                continue

            # Every recentered block has an independent position/time origin. Differentiate
            # before combining regression observations; no window may span a block boundary.
            pwm_blocks, velocity_blocks = [], []
            for d in group:
                self.dt, dStep, dtError, block_pwm, block_velocity = extractDataVectors(d)
                self.dtError.extend(dtError)
                if pwm_blocks:
                    pwm_blocks.append(np.full(2*dStep+3, np.nan))
                    velocity_blocks.append(np.full(2*dStep+3, np.nan))
                pwm_blocks.append(block_pwm)
                velocity_blocks.append(block_velocity)
            self.pwmData, self.velData = np.concatenate(pwm_blocks), np.concatenate(velocity_blocks)
            self.pwmChangeDelay = findPwmChangeDelay(group[0][:, 2])

            pwmList, self.aDiscList, self.bDiscList, step_dt = extractParametersVsPwm(
                    self.dt, dStep, self.pwmData, self.velData)
            if recordingGroups is not None:
                observed = set(np.abs(self.pwmData[np.isfinite(self.pwmData)])) - {0}
                missing = sorted(observed.difference(pwmList))
                if missing:
                    raise ValueError("Insufficient independent excitation for the regression at PWM " +
                                     ", ".join(str(int(level)) for level in missing))
            for pwm, pole, gain in zip(pwmList, self.aDiscList, self.bDiscList):
                if not math.isfinite(pole) or pole <= 0:
                    invalid_poles.append(dict(pwm=float(pwm), pole=float(pole) if math.isfinite(pole) else None,
                                              interval_s=float(step_dt)))
                else:
                    tempListForSorting.append((pwm, discToContA(pole, step_dt), discToContB(pole, gain, step_dt)))

        if invalid_poles:
            raise MotorFitRejected(sorted(invalid_poles, key=lambda x: x['pwm']))

        tempListForSorting.sort(key = lambda d: d[0])
        pwmList = [d[0] for d in tempListForSorting]
        aList = [d[1] for d in tempListForSorting]
        bList = [d[2] for d in tempListForSorting]

        def calcModelParameters(pwmList, aList, bList, nrOfFricOptStep=10):
            # pylint: disable=too-many-statements
            testData = []
            if len(data) != 0:
                testData += [data]
            testData += additionalData

            def getErrorAndParamsForFrictionComp(uFric):
                def getPwmCompPolynome(pwm, comp, degree):
                    interpolSample = 1
                    extrapolate = 100

                    linearInterpol = PiecewiseLinearFunction(pwm, comp)
                    pwmInter = np.arange(0, (pwm[-1] - pwm[0]) // interpolSample)
                    pwmInter = (pwm[-1] - pwm[0]) / (pwmInter[-1] - pwmInter[0]) * pwmInter + pwm[0]
                    pwmInter = list(pwmInter)
                    compInter = [linearInterpol.getY(v) for v in pwmInter]

                    xn = comp[-1]
                    k = (comp[-1] - comp[0]) / (pwm[-1] - pwm[0])
                    k = max(k, xn / pwm[-1])

                    xPad = np.arange(pwm[-1] + interpolSample, 1023 + extrapolate, interpolSample)
                    compPad = xn + k * (xPad - pwm[-1])

                    xAtUFric = (uFric - xn) / k + pwm[-1]
                    xPad0 = np.arange(-extrapolate, xAtUFric, interpolSample)

                    compPad0 = uFric * (xPad0 / pwm[-1])
                    pwmExt = list(xPad0) + pwmInter + list(xPad)
                    compExt = list(compPad0) + compInter + list(compPad)

                    warnings.simplefilter('ignore', RankWarning)

                    return fitPolynome(pwmExt, compExt, degree), (
                            (pwm, comp), (pwmInter, compInter), (pwmExt, compExt))

                pwmCompList = [u * b + uFric for u, b in zip(pwmList, bList)]
                p, pwmCompDiagData = getPwmCompPolynome(pwmList, pwmCompList, 32)
                contineusB = max(renderPolynome(np.arange(0, 1024, 1), p)) / 1023

                p = p / contineusB
                friction = uFric / contineusB

                pwmCompModel = getMinPolynomeRepFrom([0.0, 1023.0], p)

                pwmCompFun = SystemIdentificationObject.getPwmLinearizer(pwmCompModel)
                linearPwmList = [pwmCompFun.getY(x) for x in pwmList]

                p = np.polyfit(linearPwmList, aList, 1)

                contineusA = p[1]
                emf = p[0]
                if emf < 0:
                    emf = 0
                    contineusA = median(aList)

                modelParameters = (contineusA, contineusB, friction, emf, pwmCompModel)
                def signed_residual(block):
                    return self.calcSimResults(block, modelParameters, pwmList=pwmList, aList=aList)[-1]

                if recordingGroups is None:
                    errorSum = signed_residual(testData[0])
                else:
                    # The original primary recording contains the full PWM sweep.
                    # Studio records each level in separate, re-armed blocks. Score
                    # each at its own start; a split block must not overweight its level.
                    level_errors = []
                    for group in recordingGroups:
                        samples = sum(len(block) for block in group)
                        if samples:
                            level_errors.append(math.fsum(len(block)*signed_residual(block)
                                                         for block in group)/samples)
                    errorSum = math.fsum(level_errors)/len(level_errors)

                return errorSum, modelParameters, pwmCompDiagData

            uFric0 = 0
            uFric1 = bList[-1] * pwmList[0]

            lastFriction = 0
            for i in range(1, max(2, nrOfFricOptStep+1)):
                updateProgress(i / (nrOfFricOptStep+1))

                e0, modelParameters, pwmCompDiagData = getErrorAndParamsForFrictionComp(uFric0)

                if nrOfFricOptStep == 0:
                    return modelParameters, pwmCompDiagData

                e1, _, _ = getErrorAndParamsForFrictionComp(uFric1)

                if shouldAbort():
                    return modelParameters, pwmCompDiagData

                uFric = -e0 / (e1 - e0) * (uFric1 - uFric0) + uFric0
                uFric = max(0.0, uFric)

                e, modelParameters, pwmCompDiagData = getErrorAndParamsForFrictionComp(uFric)

                if int(round(modelParameters[2])) == int(round(lastFriction)) or uFric == 0.0:
                    break
                lastFriction = modelParameters[2]

                if e < 0:
                    uFric1 = uFric
                else:
                    uFric0 = uFric

            updateProgress(1.0)

            return modelParameters, pwmCompDiagData

        self.servoModelParameters, self.pwmCompDiagData = calcModelParameters(pwmList, aList, bList, nrOfFricOptStep=10)

        self.pwmList = pwmList
        self.aList = aList
        self.bList = bList
        self.pwmCompList = [u * b / self.servoModelParameters[1] + self.servoModelParameters[2]
                            for u, b in zip(pwmList, bList)]

        self.simVel = []
        self.simRefVel = []
        self.simError = []

        for d in [data] + additionalData:
            if len(d) == 0:
                continue
            tempSimVel, tempSimRefVel, tempSimError, errorSum = self.calcSimResults(d,
                self.servoModelParameters)


            self.simVel += list(tempSimVel)
            self.simRefVel += list(tempSimRefVel)
            self.simError += list(tempSimError)

    @staticmethod
    def getPwmLinearizer(pwmCompModel):
        p = getPolynomeFrom(pwmCompModel)
        x = np.array(pwmCompModel[0])
        y = renderPolynome(x, p)

        fun = PiecewiseLinearFunction(x, y)
        xAtZero = max(0.01, fun.getX(0, takeLowest=True))

        x = np.arange(xAtZero, 1024, (1024 - xAtZero) / len(x))
        y = renderPolynome(x, p)
        y = np.array([max(0.01, v) for v in y])

        x = list(-x[::-1]) + list(x)
        y = list(-y[::-1]) + list(y)

        return PiecewiseLinearFunction(x, y)

    def getServoSystemMatrices(self, outputDt):
        contineusA = self.servoModelParameters[0]
        contineusB = self.servoModelParameters[1]

        scaledDiscreteA = math.exp(outputDt * -contineusA)
        scaledDiscreteB = contineusB * (1.0 - scaledDiscreteA) / contineusA
        scaledDiscretePosA = (1.0 - scaledDiscreteA) / contineusA
        scaledDiscretePosB = contineusB * (outputDt - scaledDiscretePosA) / contineusA

        aMat = np.array([[1.0, scaledDiscretePosA], [0.0, scaledDiscreteA]])
        bMat = np.array([[scaledDiscretePosB], [scaledDiscreteB]])

        return (aMat, bMat)

    def getServoSystemModelParameters(self, outputDt):
        aMat, bMat = self.getServoSystemMatrices(outputDt)

        pwmCompModel = self.servoModelParameters[4]
        pwmCompFun = SystemIdentificationObject.getPwmLinearizer(pwmCompModel)

        pwmList = [i * 1023 / 255 for i in range(0, 256)]
        linearPwmList = [max(0, pwmCompFun.getX(v, takeLowest=True)) for v in pwmList]
        linearPwmList[0] = 0

        return (aMat[1, 1], bMat[1, 0], self.servoModelParameters[2], (pwmList, linearPwmList))

    def getCurrentModelParameters(self):
        _, contineusB, _, emf, _ = self.servoModelParameters

        # dy / dt = -(a + emf * abs(pwm)) * y + b * pwm =
        #         = -a * y + b * (pwm - emf / b * y * abs(pwm)) =>
        currentModelParams = [1.0, -emf / contineusB]
        return currentModelParams

    @staticmethod
    def calcSimResults(data, modelParameters, *, pwmList=None, aList=None):
        # pylint: disable=too-many-locals, too-many-statements

        contineusA, contineusB, friction, emf, pwmCompModel = modelParameters
        pwmCompFun = SystemIdentificationObject.getPwmLinearizer(pwmCompModel)

        dt = data[1, 0] - data[0, 0]
        pwmChangeDelay = findPwmChangeDelay(data[:, 2])

        realTime = data[2:, 3]
        realPos = data[2:, 1]
        pwmData = data[2:, 2]

        linearPwmData = [pwmCompFun.getY(pwm) for pwm in pwmData]

        aDict ={round(pwmCompFun.getY(abs(p))): contineusA + emf * pwmCompFun.getY(abs(p)) for p in pwmData}
        if pwmList is not None:
            aDict.update({round(pwmCompFun.getY(abs(p))): v for p, v in zip(pwmList, aList)})

        realVel = calcVelFromPos(realPos, realTime, 1)

        simVel = 0 * realPos + realVel[0]
        simPos = 0 * realPos + realPos[0]
        lastSimVel = simVel[0]
        lastSimPos = simPos[0]

        for i, linearPwm in enumerate(linearPwmData[0:-3]):
            aTemp = aDict[round(abs(linearPwm))]
            adTemp = math.exp(dt * -aTemp)
            bdTemp = contineusB * (1.0 - adTemp) / aTemp

            pwmSlice = linearPwmData[max(i - 2, 0):i + 2]
            constPwm = all(pwmSlice[0] == d for d in pwmSlice[1:])

            if constPwm:
                newVel = (adTemp * lastSimVel +
                    bdTemp * (linearPwm - friction * sign(lastSimVel)))

                if sign(newVel) != sign(lastSimVel):
                    subSetp = 10
                    for _ in range(0, subSetp):
                        aTemp = aDict[round(abs(linearPwm))]
                        adTemp = math.exp((dt / subSetp) * -aTemp)
                        bdTemp = contineusB * (1.0 - adTemp) / aTemp

                        newVel = (adTemp * lastSimVel +
                            bdTemp * (linearPwm - friction * sign(lastSimVel)))

                        lastSimPos += (dt / subSetp) * (lastSimVel + newVel) / 2
                        lastSimVel = newVel
                else:
                    lastSimPos += dt * (lastSimVel + newVel) / 2
                    lastSimVel = newVel
            else:
                newVel = realVel[i+1]
                lastSimPos += dt * (lastSimVel + newVel) / 2
                lastSimVel = newVel

            simVel[i + 1] = lastSimVel
            simPos[i + 1] = lastSimPos


        realVel = calcVelFromPos(realPos, realTime, 1)[1:-3]
        simVel = simVel[1:-3]
        linearPwmData = linearPwmData[1:]

        simError = realVel - simVel
        temp = [e**1 * sign(pwm) for e, pwm in zip(simError, linearPwmData)]
        temp = [calcSpikeResistantAvarage(temp[i:i + pwmChangeDelay], excluded=0.2)
                for i in range(0, len(temp) - pwmChangeDelay)]
        l = max(1, int(len(temp) * 0.05))
        temp = sorted(temp)[l:-l]
        errorSum = sum(temp) / len(temp)
        errorSum = (abs(errorSum)) * sign(errorSum)

        return (simVel, realVel, simError, errorSum)
